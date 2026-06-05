#!/usr/bin/env python
# -*- coding: UTF-8 -*-

import os
import sys
import cv2
import numpy as np
import rospy
import time
import torch
import datetime
import threading
import queue

from sensor_msgs.msg import Image
from common_msgs.msg import Objects, Obj, DetEnable
from cv_bridge import CvBridge

# 引入 Ultralytics YOLOE
pkg_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
third_party_path = os.path.join(pkg_path, 'third_party')
if third_party_path not in sys.path:
    sys.path.insert(0, third_party_path)
    
from ultralytics import YOLOE

class ImageSaver:
    def __init__(self, save_dir):
        self.save_dir = save_dir
        os.makedirs(self.save_dir, exist_ok=True)
        self.queue = queue.Queue(maxsize=100)
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()

    def _worker(self):
        while True:
            task = self.queue.get()
            if task is None: break
            img, labels = task
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
            filename = os.path.join(self.save_dir, f"{ts}_{'_'.join(labels)}.jpg")
            try:
                cv2.imwrite(filename, img)
            except Exception as e:
                rospy.logerr(f"Image save failed: {e}")
            self.queue.task_done()

    def save(self, img, labels):
        try:
            self.queue.put_nowait((img.copy(), labels))
        except queue.Full:
            rospy.logwarn_throttle(2.0, "Image save queue full, dropping frame.")

class FastDetectorNode:
    def __init__(self):
        rospy.init_node('object_detection_node')
        self.bridge = CvBridge()
        
        # 加载参数
        ns = rospy.get_param('~param_namespace', 'object_detection')
        
        model_path = rospy.get_param(f'/{ns}/model/path', '')
        if '$(find' in model_path:
            import rospkg
            rp = rospkg.RosPack()
            pkg_name = model_path.split('$(find ')[1].split(')')[0]
            pkg_path_ros = rp.get_path(pkg_name)
            model_path = model_path.replace(f'$(find {pkg_name})', pkg_path_ros)
            
        self.conf_thres = rospy.get_param(f'/{ns}/model/conf_threshold', 0.5)
        self.target_classes = rospy.get_param(f'/{ns}/detection/target_classes', ["square_frame", "red_balloon"])
        self.use_half = rospy.get_param(f'/{ns}/model/use_half', False)
        self.red_thresh = rospy.get_param(f'/{ns}/balloon_tracking/red_channel_threshold', 60)
        self.is_sim = rospy.get_param(f'/{ns}/environment/is_simulation', False)
        self.show_vis = rospy.get_param(f'/{ns}/visualization/show_window', True)
        
        self.save_enabled = rospy.get_param(f'/{ns}/image_saving/enabled', False)
        self.save_classes = rospy.get_param(f'/{ns}/image_saving/save_classes', [])
        # 如果用户配置里没有 max_process_fps，这里默认兜底 10 Hz 防止系统卡死
        self.max_fps = rospy.get_param(f'/{ns}/max_process_fps', 10.0) 
        
        # 初始化模型
        self.device = "cuda:0" if torch.cuda.is_available() else "cpu"
        rospy.loginfo(f"Loading YOLOE from {model_path} on {self.device}")
        self.model = YOLOE(model_path)
        self.model.to(self.device)
        self.model.eval()
        
        # YOLOE model 初始化 (融合、半精度化)
        if hasattr(self.model.model, 'fuse'):
            self.model.model.fuse()
            
        if self.use_half and "cuda" in self.device:
            self.model.model.half()
            
        # 注意: 之前为了规避 InferenceTensor bug 使用的手动 requires_grad 和 inplace=False
        # 现已在 ultralytics/utils/torch_utils.py 中彻底修复 (替换为 no_grad)。
        # 这里可以直接保留原生的 inplace 激活函数以获得最佳显存和性能。

        # 检查 clip 和重置类别 (对于已完成微调的 best.pt，自身已经记录了 names 和 pe，无需再次通过 clip 提取)
        self.model_names = self.model.names if hasattr(self.model, 'names') else self.model.model.names
        
        # 仅在模型不包含目标类时，才尝试动态获取 CLIP embedding
        if not all(cls_name in self.model_names.values() for cls_name in self.target_classes):
            try:
                text_pe = self.model.get_text_pe(self.target_classes)
                self.model.set_classes(self.target_classes, text_pe)
                self.model_names = self.model.names if hasattr(self.model, 'names') else self.model.model.names
            except Exception as e:
                rospy.logwarn(f"Failed to extract CLIP features for zero-shot classes, relying on pre-trained weights: {e}")

        # dict mapping id -> class name string
        self.model_names = self.model.names if hasattr(self.model, 'names') else self.model.model.names
        # list of target ids
        self.target_ids = [k for k, v in self.model_names.items() if v in self.target_classes]
        
        # 图像保存器
        self.saver = None
        if self.save_enabled:
            log_dir = rospy.get_param('/log_dir', '/tmp')
            self.saver = ImageSaver(os.path.join(log_dir, "detection_images"))
            
        self.detection_enabled = True
        self.last_proc_time = 0.0
        
        # ROS 订阅与发布
        img_topic = rospy.get_param(f'/{ns}/topics/image_input', '/camera/color/image_raw')
        out_topic = rospy.get_param(f'/{ns}/topics/detection_output', '/objects')
        ctrl_topic = rospy.get_param(f'/{ns}/topics/control_input', '/detect_ctrl')
        
        rospy.Subscriber(ctrl_topic, DetEnable, self.ctrl_cb)
        self.pub = rospy.Publisher(out_topic, Objects, queue_size=10)
        self.sub = rospy.Subscriber(img_topic, Image, self.img_cb, queue_size=1)
        
        rospy.loginfo("Fast YOLOE Detector Node started successfully.")

    def ctrl_cb(self, msg):
        self.detection_enabled = msg.is_open
        
    def find_red_center(self, bgr_img, x1, y1, x2, y2):
        roi = bgr_img[y1:y2, x1:x2]
        if roi.size == 0: return (x1+x2)//2, (y1+y2)//2
        red_mask = roi[:, :, 2] > self.red_thresh
        coords = np.column_stack(np.where(red_mask))
        if len(coords) == 0:
            return (x1+x2)//2, (y1+y2)//2
        cy, cx = np.mean(coords, axis=0).astype(int)
        return cx + x1, cy + y1

    def img_cb(self, msg):
        now = time.time()
        # FPS 节流防暴走
        if now - self.last_proc_time < (1.0 / self.max_fps):
            return
            
        if not self.detection_enabled:
            # 如果仅仅处于关闭状态，且开启了显示，原逻辑还会刷新 imshow，
            # 但为了极致性能，我们这里直接丢弃图像，让黑屏或定格即可
            return
            
        self.last_proc_time = now
        
        try:
            # 直接强制让底层 C++ 库进行跨平台的颜色空间自适应转换
            img_bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logerr(f"CVBridge Error: {e}")
            return
            
        # 抛弃旧版本的 is_simulation 手动翻转，统一自动转为模型所需的 RGB
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        
        # 执行推理 (Ultralytics内部会自动使用 inference_mode)
        results = self.model.predict(
            source=img_rgb,
            conf=self.conf_thres,
            device=self.device,
            half=(self.use_half and "cuda" in self.device),
            verbose=False
        )
            
        out_msg = Objects()
        out_msg.header = msg.header
        out_msg.source_id = 0
        
        vis_img = None
        if self.show_vis or self.saver:
            vis_img = img_bgr.copy()
            
        save_labels_found = set()
        
        if results and results[0].boxes is not None and len(results[0].boxes) > 0:
            b = results[0].boxes
            boxes = b.xyxy.cpu().numpy().astype(int)
            confs = b.conf.cpu().numpy()
            clss = b.cls.cpu().numpy().astype(int)
            
            for (x1, y1, x2, y2), conf, cid in zip(boxes, confs, clss):
                if cid not in self.target_ids:
                    continue
                    
                name = self.model_names[cid]
                
                # 越界保护
                h, w = img_bgr.shape[:2]
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(w-1, x2), min(h-1, y2)
                
                # 计算中心
                if "balloon" in name.lower():
                    cx, cy = self.find_red_center(img_bgr, x1, y1, x2, y2)
                else:
                    cx, cy = (x1+x2)//2, (y1+y2)//2
                    
                # 组装 ROS 消息
                obj = Obj()
                obj.class_name = name
                obj.left_top_x, obj.left_top_y = x1, y1
                obj.right_bottom_x, obj.right_bottom_y = x2, y2
                obj.center_x, obj.center_y = int(cx), int(cy)
                obj.score = float(conf)
                obj.header = msg.header
                out_msg.objects.append(obj)
                
                if name in self.save_classes:
                    save_labels_found.add(name)
                
                # 渲染可视化
                if vis_img is not None:
                    cv2.rectangle(vis_img, (x1, y1), (x2, y2), (0,255,0), 2)
                    cv2.circle(vis_img, (cx, cy), 5, (0,0,255), -1)
                    cv2.putText(vis_img, f"{name} {conf:.2f}", (x1, max(20, y1-10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
                                
        self.pub.publish(out_msg)
        
        # 屏幕展示或图片保存
        if vis_img is not None:
            proc_ms = (time.time() - now) * 1000
            
            if self.saver and save_labels_found:
                cv2.putText(vis_img, f"{proc_ms:.1f}ms", (10, 30), 
                            cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,255), 2)
                self.saver.save(vis_img, list(save_labels_found))
                
            if self.show_vis:
                cv2.imshow("Fast YOLOE Detection", vis_img)
                cv2.waitKey(1)

if __name__ == '__main__':
    try:
        node = FastDetectorNode()
        rospy.spin()
        cv2.destroyAllWindows()
    except rospy.ROSInterruptException:
        pass
