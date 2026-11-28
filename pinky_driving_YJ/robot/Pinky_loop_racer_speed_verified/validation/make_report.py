import json,sys,hashlib
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from validation.simulate import scenarios
root=Path(__file__).resolve().parent
base=json.loads((root/'baseline.json').read_text());fixed=json.loads((root/'revised.json').read_text())
fig,axes=plt.subplots(2,6,figsize=(17,6),constrained_layout=True)
for ax,b,r in zip(axes.ravel(),base,fixed):
    for x0,y0,x1,y1 in scenarios(r['width'])[r['name']][0]:
        ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor='#e7edf0',edgecolor='none'))
    for data,color,label in [(b,'#d75454','Before'),(r,'#16836c','After')]:
        ax.plot([t[1] for t in data['trace']],[t[2] for t in data['trace']],color=color,label=label,lw=2)
    ax.set_aspect('equal');ax.autoscale();ax.set_title(r['name']+' / '+str(int(r['width']*100))+'cm',fontsize=9);ax.grid(alpha=.15)
axes[0,0].legend(fontsize=8);fig.suptitle('2D closed-loop trajectories — 0.10 m/s cap; no ROS or hardware validation')
fig.savefig(root/'trajectories.png',dpi=170);plt.close(fig)
sets=['baseline','revised','stress','delay_braking','extreme']
lines=[]
for name in sets:
    data=json.loads((root/(name+'.json')).read_text())
    for r in data:
        passed=r['safe_stop'] if r['expected']=='safe_stop' else r['reached']
        lines.append(f"| {name} | {r['name']} | {r['width']:.2f} | {'통과' if passed else '미통과'} | {'있음' if r['collision'] else '없음'} | {r['seconds']:.1f} |")
report='''# 통합 레이서 교차 검증 보고서 — 2026-11-25

## 결론

기존 코드의 코너 정체를 재현하고 수정했다. 폭 30/40cm의 시험 통로에서 수정 후 36개 시나리오(통과 목표30, 막다른 길 정지6)는 모두 각 목표를 만족했다. 추가 극한4개 중 18cm 좌코너와22cm 헤어핀은 정체하여 목표에 미달했다. 모든 시험에서 샘플링 기반 차체 접촉 검사는 충돌을 검출하지 않았다. **모든 환경의 무충돌·무정지 또는 실기 성공을 보장하는 결과는 아니다.**

## 방법과 독립성

- 실제 배포 Planner, PivotRecovery, Observation, slew를 호출하는 2D 폐루프 시뮬레이션. 임의의 코너 정답을 계획기에 주지 않았다.
- 360개 라이다 광선, 5mm 거리 간격의 레이캐스팅. 차체 크기는 배포 설정 110mm 폭, 앞40mm/뒤85mm.
- 제어0.1초, 이동 적분0.025초. 회전 및 전진 속도 제한을 적용했다.
- 충돌 판정은 계획기의 body_distance를 재사용하지 않고, 전체 직사각형 차체를 약2mm 간격으로 샘플링해 독립적인 통로 점유 판정으로 검사했다. 연속시간의 해석적 무충돌 증명은 아니다.
- baseline/revised/stress 결과는 정지 명령을 즉시 반영한 초기 모델. delay_braking/extreme 결과는 제동 가속도를 적용하고 지연된 과거 자세에서 라이다를 생성한 강화 모델이다. 두 모델의 결과를 혼동하지 않도록 원시 JSON을 분리했다.
- stress: 상한0.22m/s, 고정 시드42, 라이다 거리 표준편차1mm 노이즈. delay_braking은 여기에100ms 지연과 유한 제동을 추가했다. 카메라 제한을 우회한 합성 시험이며 실제 설정의0.10m/s 미수신 상한은 변경하지 않았다.
- extreme:18cm 좌코너,22cm 헤어핀,300ms 지연 S코너,주행 중25cm 앞에 통로를 막는 장애물 생성.
- ROS2/rclpy와 Gazebo는 이 환경에 없다. 모터 가드의 fault와 센서 fresh 함수는 실제 소스 함수를 추출하여 격리 검사했다. DDS/QoS/서비스/실제 ROS 노드 통합 검증은 아니다.

## 확인한 결함과 수정

1. 기존 계획은 짧은 전진 가능 공간과 약한 우회전 우선순위를 사용해 좌코너에서도 오른쪽 구석을 선택했다. 수정 후에는 후보 끝 방향에서 차체 폭을 고려한 관측 가능한 통로 길이를 점수에 반영한다. 이 점수는 선호도이며 기존 충돌·미관측 영역 검사를 우회하지 않는다.
2. 복구는 좁은 각도 두 개에서 출구를 발견하면 반대/큰 각도를 보지 않았다. 좌우8개를 비교하고 이어지는 통로 길이를 평가한다. 회전 한도와 최근 경로 역방향 거부는 유지했다.
3. 랩 기록 간격에서 절대시각과 상대시각을 뺐다. 실제 monotonic 시간이 큰 경우 정지 중에도 매 프레임 기록되던 오류를 수정했다.
4. 부분랩 용량/시간 초과 시 리셋 이벤트를 내보내 학습 상태도 중단한다.
5. 센서 timeout 시 부분랩과 속도 시험을 즉시 무효화한다. 저장 경로가 뒤쪽에 잡히면 시험 속도를 복원한다.
6. 저장 reference의 length_m에 유한 양수 검사를 추가했다.

## 코드 검사

61개 unittest 통과. 기존54개에 출구 좌우 비교, 절대시각 기반 기록 빈도, 부분랩 제한 이벤트, 손상된 길이, 전체 라이다 결손, 수신/타임스탬프 신선도, 모터 가드 fault 계약 검사를 추가했다. 문법 검사도 통과했다. 세부 출력은 unit_tests.txt.

## 연속 랩 및 기억

합성 사각 순환 트랙에서 실제 계획기·복구·LapObserver·Experience를 연결했다.111.3초 동안3랩, 모든1113계획이DRIVE였고 충돌 검출은0회다. 저장 경로를694주기에서 사용했고 reference 파일의 저장 및새 객체 재로드가 성공했다. LapWriter는 이 시험에 연결하지 않아 이벤트의save_queued는false이며, reference의 백그라운드 저장은 별도로 검증됐다.

랩타임은36.7 /37.1 /37.4초였다. **속도 향상은 입증되지 않았다.** 상한0.10m/s 조건이었으며 느려진 랩을 개선으로 채택하지 않고ROLLBACK_LAP_NOT_IMPROVED를 실행했다. 신경망 강화학습, 전역 최적라인, 누적 성능 향상 보장은 구현된 기능이 아니다.

## 남은 실패와 한계

- 폭18cm 좌코너와22cm 헤어핀에서 무충돌 정지했지만 통과에 실패했다. 공간이 물리적으로 불가능하다고 판정한 것이 아니라 현재 계획기의 진행 능력 한계다.
- 순환 방향과 역주행 억제는 전역 보장이 아니다. 복구 경로의 최근 주행 이력 검사와 랩 방향 조건을 시험했으며 모든 대칭/분기 환경을 망라하지 않았다.
- 실제 노드의160ms 제어 제한,80ms 가드 제한,250ms 명령 lease를 폐루프 모델에 적용하지 않았다. 호스트 실행 중160ms 이상 지연도 관측됐다. CPU 공유/스케줄링을 포함한 호스트 값이며 Pi 실시간 성능이나 무정지를 입증하지 못한다. 제한을 늘리거나 보호를 해제하지 않았다.
- 카메라 영상, 노출/가림, 마커, 실제 라이다 오프셋 오차, 휠슬립, 엔코더 드리프트, 배터리 저하와 실제 마찰계수는 미검증이다.
- 알려진 합성 트랙과 고정 시드 시험이다. 사용자 실제 트랙/센서 로그에서 재검증해야 한다. 그림과 성공률을 실제 로봇 랩타임으로 해석하면 안 된다.

## 시나리오별 결과

시간은 시뮬레이션 시간이며 서로 다른 길이의 트랙끼리 성능 비교 값이 아니다. 막다른 길과 생성 장애물의 기대 동작은 정지다.

| 묶음 | 형상 | 폭(m) | 기대 동작 | 충돌 검출 | 시간(s) |
|---|---|---:|---|---|---:|
'''+ '\n'.join(lines)+'''

## 재현 명령

프로젝트 폴더에서 실행한다. ROS 없이 Python3와 NumPy로 시뮬레이션을 실행할 수 있다. 그림 생성에는matplotlib이 추가로 필요하다.

```bash
OPENBLAS_NUM_THREADS=1 python3 -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python3 validation/simulate.py --output validation/rerun.json
OPENBLAS_NUM_THREADS=1 python3 validation/simulate.py --noise --cap .22 --age .1 --output validation/rerun_delay.json
OPENBLAS_NUM_THREADS=1 python3 validation/extreme_test.py
OPENBLAS_NUM_THREADS=1 python3 validation/loop_test.py
```

현재simulate.py는 유한 제동 모델이다. 초기 모델 원시 결과도 비교 증거로 보존했다. 기존 배포본은baseline_integrated.zip에 보존했다. 실행 시간에 따른 후보 계산 예산 때문에 재실행 궤적은 호스트 부하에 따라 달라질 수 있다.
'''
(root/'TEST_REPORT_ko.md').write_text(report)
manifest={str(p.relative_to(root.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (root.parent/'pinky_loop_racer').glob('*.py')}
(root/'source_sha256.json').write_text(json.dumps(manifest,indent=2))
