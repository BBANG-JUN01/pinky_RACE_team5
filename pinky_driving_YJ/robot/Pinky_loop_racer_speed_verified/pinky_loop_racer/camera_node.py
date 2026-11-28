import io,json,time,threading,glob
import numpy as np
try:
    import cv2 as _cv2        # apt python3-opencv on the Pi: JPEG decode ~3x faster than PIL
except ImportError:
    _cv2=None
from PIL import Image as PILImage
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import Image,CompressedImage
from std_msgs.msg import String
from .vision import CameraFeatures
from .ros_support import parameters,sensor_qos,stamp,ros_now
from . import frame_sources

class CameraNode(Node):
    def __init__(self):
        super().__init__('loop_camera');self.cfg=parameters(self)
        self.pub=self.create_publisher(String,'loop/vision',1)
        self.marker_pub=self.create_publisher(String,'loop/markers',1)
        self.markers=None;self.marker_error=None
        try:
            from .markers import MarkerEstimator
            self.markers=MarkerEstimator(self.cfg)
        except Exception as exc:self.marker_error=f'{type(exc).__name__}: {exc}'
        self.open_errors=[]
        self.lock=threading.Lock();self.latest=None;self.subscription=None;self.source='NONE'
        self.last_discovery=0.;self.features=CameraFeatures();self.quit=threading.Event();self.cap=None
        self.worker=threading.Thread(target=self.work,daemon=True);self.worker.start()
        self.create_timer(2.,self.discover)
        if self.topic_mode:self.discover()
    @property
    def topic_mode(self):
        """camera_topic set: never open the camera device (pinky_cam_pub owns it)."""
        return bool(self.cfg.camera_topic) and self.cfg.camera_topic!='none'
    def discover(self):
        if self.subscription is not None:return
        if self.topic_mode:
            # Subscribe by (namespace-resolved) name right away; no discovery race and
            # no fallback to the device, so the camera is never opened twice.
            self.subscription=self.create_subscription(CompressedImage,self.cfg.camera_topic,self.receive,sensor_qos())
            try:self.source=self.resolve_topic_name(self.cfg.camera_topic)
            except Exception:self.source=self.cfg.camera_topic
            return
        choices=[]
        for name,types in self.get_topic_names_and_types():
            if 'sensor_msgs/msg/CompressedImage' in types:choices.append((0,name,CompressedImage))
            elif 'sensor_msgs/msg/Image' in types and not any(x in name.lower() for x in ('depth','infra','disparity')):choices.append((1,name,Image))
        if choices:
            _,name,kind=sorted(choices,key=lambda x:(x[0],x[1]))[0]
            self.subscription=self.create_subscription(kind,name,self.receive,sensor_qos());self.source=name
    def receive(self,msg):
        with self.lock:self.latest=msg
    def decode(self,msg):
        if isinstance(msg,CompressedImage):
            if _cv2 is not None:
                bgr=_cv2.imdecode(np.frombuffer(bytes(msg.data),np.uint8),_cv2.IMREAD_COLOR)
                if bgr is None:raise ValueError('JPEG decode failed')
                return bgr[:,:,::-1]
            return np.array(PILImage.open(io.BytesIO(bytes(msg.data))).convert('RGB'))
        channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1}.get(msg.encoding)
        if channels is None:raise ValueError('Unsupported camera encoding '+msg.encoding)
        a=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*channels]
        a=a.reshape(msg.height,msg.width,channels)
        if channels==1:return np.repeat(a,3,axis=2)
        a=a[:,:,:3]
        return a[:,:,::-1] if msg.encoding.startswith('bgr') else a
    def report(self,**data):self.pub.publish(String(data=json.dumps(data,allow_nan=False)))
    def open_usb(self):
        # picamera2 -> GStreamer libcamerasrc -> V4L2 (MJPG/YUYV/default) for each /dev/video*.
        src,errors=frame_sources.open_first(self.cfg.camera_device,self.cfg.camera_width,self.cfg.camera_height,
                                             log=self.get_logger().info,fps=self.cfg.camera_fps)
        self.open_errors=errors
        if src is None:
            self.report(ok=False,reason='NO_CAMERA_STREAM',tried=[e[0] for e in errors][:12],source=self.source)
            if errors:self.get_logger().warn('camera: '+'; '.join(f'{a} -> {b}' for a,b in errors[:6]))
            return
        self.cap=src;self.source=src.name
    def publish_markers(self,image,image_stamp):
        if self.markers is None:
            self.marker_pub.publish(String(data=json.dumps(dict(ok=False,reason='MARKER_DETECTOR_UNAVAILABLE',error=self.marker_error))));return
        result=self.markers.process(image)
        self.marker_pub.publish(String(data=json.dumps(dict(ok=True,stamp=image_stamp,source=self.source,**result),allow_nan=False)))
    def work(self):
        last_usb_attempt=-10.
        while not self.quit.wait(.02 if self.cap is not None or self.subscription is not None else .2):
            try:
                with self.lock:msg=self.latest;self.latest=None
                if msg is not None:
                    image=self.decode(msg);image_stamp=stamp(msg)
                elif self.subscription is None and not self.topic_mode:
                    if self.cap is None and time.monotonic()-last_usb_attempt>5:
                        last_usb_attempt=time.monotonic();self.open_usb()
                    if self.cap is None:continue
                    # Process at most camera_fps frames per second (CPU load of this process).
                    if time.monotonic()-getattr(self,'last_frame',0.)<1./self.cfg.camera_fps:continue
                    self.last_frame=time.monotonic()
                    image=self.cap.read()
                    if image is None:
                        self.cap.close();self.cap=None;self.report(ok=False,reason='USB_FRAME_FAILED',source=self.source);continue
                    image_stamp=ros_now(self)
                else:continue
                if not -.05<=ros_now(self)-image_stamp<=self.cfg.camera_timeout:
                    self.report(ok=False,reason='CAMERA_FRAME_STALE',source=self.source);continue
                try:self.publish_markers(image,image_stamp)
                except Exception as exc:self.marker_pub.publish(String(data=json.dumps(dict(ok=False,reason='MARKER_ERROR',error=str(exc)))))
                result=self.features.update(image,time.monotonic())
                self.report(ok=True,source=self.source,stamp=image_stamp,**result)
            except Exception as exc:self.report(ok=False,reason='CAMERA_ERROR',error=str(exc),source=self.source)
    def close(self):
        self.quit.set();self.worker.join(timeout=2)
        if self.cap is not None:self.cap.close()

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=CameraNode()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.close();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
