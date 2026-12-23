#!/usr/bin/env python3
import torch

torch.set_num_threads(2)
torch.set_num_interop_threads(1)
from ultralytics import YOLO
import cv2
import io
import numpy as np
from PIL import Image as PILImage
from .config import RecogRobotConfig,RecogData,RealRobotConfig,DebugConfig,StatusParameter,get_target_pixel

class pixel:
    width: int = 0
    height: int = 0

class Recognition:
    def __init__(self,show_log,status):
        self.status = status
        self.yolo_model = YOLO(RecogRobotConfig.recog_model_path)
        self.min_confidence = RecogRobotConfig.recog_min_confidence
        self.depth_min_distance =RecogRobotConfig.depth_min_distance
        self.depth_max_dinstace = RecogRobotConfig.depth_max_distance
        self.yolo_result = None
        self.camera_info_msg = None
        self.camera_image_msg = None
        self.camera_depth_msg = None
        self.can_get_distance = False
        self.nearest_gift = None
        self.nearest_bag = None
        self.bag_distance = 0
        self.gift_distance = 0
        self.pixel_average = 0
        self.last_see_direction = 0
        self.show_log = show_log
        # __init__
        self.last_processed_image = None
        # Tracking関連
        self.track_ids = {
            0: None,  # Gift
            1: None,  # Bag
        }
        self.track_lost_count = {
            0: 0,
            1: 0,
        }
        self.track_lost_limit = 5
        self.new_track_confidence = 0.4
        # Depth関連パラメータ
        self.depth_roi_ratio = 0.5
        self.depth_outlier_threshold = 0.10  # [m]
        self.depth_min_valid_ratio = 0.2

        # デバッグ情報
        self.depth_valid_ratio = 0.0
        self.depth_median = None
        self.depth_std = None
        if RealRobotConfig.debug_mode:
            cv2.namedWindow("YOLO Detection")
            cv2.createTrackbar("Gift Distance (cm)","YOLO Detection",200, 300,lambda x: None)
            cv2.createTrackbar("Bag Distance (cm)","YOLO Detection",200, 300,lambda x: None)

                # ========================================
        # RGB-Depth Alignment
        # ========================================

        # RGB camera intrinsics
        self.color_fx = 614.822021484375
        self.color_fy = 614.960205078125
        self.color_cx = 330.6995849609375
        self.color_cy = 236.18003845214844

        self.color_width = 640
        self.color_height = 480

        # Depth camera intrinsics
        self.depth_fx = 386.47991943359375
        self.depth_fy = 386.47991943359375
        self.depth_cx = 324.8201904296875
        self.depth_cy = 239.56777954101562

        self.depth_width = 640
        self.depth_height = 480

        # Depth -> Color extrinsics
        # RealSenseのrotationはcolumn-major
        self.depth_to_color_R = np.array([
            0.9998694658279419,
            0.004123973660171032,
            -0.015622174367308617,
            -0.0040751309134066105,
            0.9999867081642151,
            0.003157049650326371,
            0.015634985640645027,
            -0.0030929751228541136,
            0.9998729825019836
        ], dtype=np.float32).reshape(3, 3, order="F")

        self.depth_to_color_t = np.array([
            0.014946024864912033,
            0.00030992229585535824,
            0.0003218703786842525
        ], dtype=np.float32)

        # 逆投影用の係数を事前計算
        u, v = np.meshgrid(
            np.arange(self.depth_width, dtype=np.float32),
            np.arange(self.depth_height, dtype=np.float32)
        )

        self.depth_ray_x = (
            u - self.depth_cx
        ) / self.depth_fx

        self.depth_ray_y = (
            v - self.depth_cy
        ) / self.depth_fy

        # Alignmentのデバッグ表示
        self.show_aligned_depth = True

    def get_debug_distance(self, name):
        value = cv2.getTrackbarPos(f"{name} Distance (cm)","YOLO Detection")
        return value / 100.0
    
    #カメラの基本情報を取得し、確認する関数
    def check_image_depth_camera(self):
        self.can_get_distance = False
        self.show_log("カメラの基本情報を取得し、正しく起動可能そうか確認する関数を起動します")
        if self.camera_info_msg == None or self.camera_depth_msg == None:
            self.show_log("depth画像またはimage画像どちらかのmsgが送られてきていません","error")
            return False
        if self.camera_info_msg.width != self.camera_depth_msg.width or self.camera_info_msg.height !=self.camera_depth_msg.height:
            self.show_log("depth画像とimage画像のサイズが一致していません","error")
            return False
        self.show_log("depth画像とimage画像のサイズが一致することを確認しました")
        self.can_get_distance = True
        return True

    def align_depth_to_color(self, depth):

        if depth.shape != (
            self.depth_height,
            self.depth_width
        ):
            self.show_log(
                f"Depth画像サイズが想定と異なります: "
                f"{depth.shape}",
                "warn"
            )
            return None

        # ========================================
        # 1. 有効なDepth画素を抽出
        # ========================================

        valid = np.isfinite(depth) & (depth > 0)

        if not np.any(valid):
            return np.zeros(
                (self.color_height, self.color_width),
                dtype=np.float32
            )

        z = depth[valid]

        # ========================================
        # 2. Depth画像から3次元座標に逆投影
        # ========================================

        x = self.depth_ray_x[valid] * z
        y = self.depth_ray_y[valid] * z

        points_depth = np.stack(
            (x, y, z),
            axis=0
        )

        # ========================================
        # 3. RGBカメラ座標系に変換
        # ========================================

        points_color = (
            self.depth_to_color_R @ points_depth
            + self.depth_to_color_t[:, None]
        )

        xc = points_color[0]
        yc = points_color[1]
        zc = points_color[2]

        valid_z = zc > 0

        xc = xc[valid_z]
        yc = yc[valid_z]
        zc = zc[valid_z]

        # ========================================
        # 4. RGB画像上に再投影
        # ======================================== 0.85

        uc = self.color_fx * xc / zc + self.color_cx
        vc = self.color_fy * yc / zc + self.color_cy

        # ========================================
        # 5. RGB画像の範囲内にある点のみ使用
        # ========================================

        inside = (
            (uc >= 0)
            & (uc < self.color_width - 1)
            & (vc >= 0)
            & (vc < self.color_height - 1)
        )

        uc = uc[inside]
        vc = vc[inside]
        zc = zc[inside]

        # ========================================
        # 6. RGB座標系のDepth画像を生成
        # ========================================

        aligned = np.full(
            self.color_width * self.color_height,
            np.inf,
            dtype=np.float32
        )

        u0 = np.floor(uc).astype(np.int32)
        v0 = np.floor(vc).astype(np.int32)

        # 近傍4画素に投影して欠損を抑制
        for du, dv in (
            (0, 0),
            (1, 0),
            (0, 1),
            (1, 1)
        ):
            indices = (
                (v0 + dv) * self.color_width
                + (u0 + du)
            )

            # 同じ画素に複数の点が投影された場合、
            # 最も手前のDepthを採用
            np.minimum.at(aligned, indices, zc)

        aligned[np.isinf(aligned)] = 0.0

        return aligned.reshape(
            self.color_height,
            self.color_width
        )


    #画像認識して、どこにgiftオブジェクトがあるか
    def check_object_pos_in_pixel(self):
        if self.yolo_result is None:
            return None
        for class_id in [0, 1]:
            candidates = []
            for box in self.yolo_result.boxes:
                if int(box.cls[0].item()) != class_id:
                    continue
                if box.id is None:
                    continue
                candidates.append(box)
            selected_box = None
            current_id = self.track_ids[class_id]
            #既存のTracking IDを優先
            if current_id is not None:
                for box in candidates:
                    track_id = int(box.id[0].item())
                    if track_id == current_id:
                        selected_box = box
                        break
                if selected_box is None:
                    self.track_lost_count[class_id] += 1
                    if self.track_lost_count[class_id] \
                            < self.track_lost_limit:
                        continue
                    # 一定期間見失ったら追跡解除
                    self.track_ids[class_id] = None
                    self.track_lost_count[class_id] = 0
            #新規オブジェクトの探索
            if selected_box is None:
                valid_candidates = [box for box in candidates if float(box.conf[0].item())>= self.new_track_confidence]
                if not valid_candidates:
                    continue
                selected_box = max(valid_candidates, key=lambda box: float(box.conf[0].item()))
            #Tracking情報を保存
            self.track_ids[class_id] = int(selected_box.id[0].item())
            self.track_lost_count[class_id] = 0
            if class_id == 0:
                self.nearest_gift = selected_box
            elif class_id == 1:
                self.nearest_bag = selected_box

    #画像認識関連情報のcleanup
    def check_object_clean_up(self):
        self.nearest_gift = None
        self.nearest_bag = None
        self.gift_distance = 0.0
        self.bag_distance = 0.0
        self.pixel_average = 0.0

    def get_depth_image(self):

        msg = self.camera_depth_msg

        if msg is None:
            return None

        if msg.encoding != "16UC1":
            self.show_log(
                f"未対応のencoding: {msg.encoding}",
                "warn"
            )
            return None

        dtype = np.dtype(
            ">u2" if msg.is_bigendian else "<u2"
        )

        depth = np.ndarray(
            shape=(msg.height, msg.width),
            dtype=dtype,
            buffer=bytes(msg.data),
            strides=(msg.step, 2)
        )

        # mm -> m
        depth = depth.astype(np.float32) / 1000.0

        # ========================================
        # RGB座標系への位置合わせ
        # ========================================

        aligned_depth = self.align_depth_to_color(depth)

        if aligned_depth is None:
            return None

        # ========================================
        # デバッグ表示
        # ========================================

        if self.show_aligned_depth:

            depth_vis = np.clip(
                aligned_depth / 3.0 * 255,
                0,
                255
            ).astype(np.uint8)

            depth_vis = cv2.applyColorMap(
                depth_vis,
                cv2.COLORMAP_JET
            )

            depth_vis[aligned_depth == 0] = (0, 0, 0)

            cv2.imshow("Aligned Depth", depth_vis)

        return aligned_depth
    # 画像のあるpixelにおける距離を求める
    def get_depth(self, x, y):
        if self.camera_depth_msg is None:
            self.show_log("depth画像が取得できていません")
            return None
        x = int(x)
        y = int(y)
        if not(0 <= x <self.camera_depth_msg.width and 0 <= y <self.camera_depth_msg.height):
            self.show_log("depth画像の参照範囲外です")
            return None
        if self.camera_depth_msg.encoding != "16UC1":
            self.show_log(f"未対応のencoding記法です {self.camera_depth_msg.encoding}","warn")
            return None
        #byte列をごちゃごちゃする(どの向きの列で来てるのか)
        dtype = np.dtype('>u2' if self.camera_depth_msg.is_bigendian else '<u2')
        # バイト列から指定ピクセルの深度値を取得
        offset = y * self.camera_depth_msg.step + x * 2
        depth_mm = np.frombuffer(self.camera_depth_msg.data,dtype=dtype,count=1,offset=offset)[0]
        if not self.depth_min_distance <= depth_mm <=self.depth_max_dinstace:
            self.show_log("指定された範囲外の距離結果がでました")
            return None
        #m単位に戻す
        return float (depth_mm) /1000.0

    #def 加重平均用
    def weighted_average(self,w,h,i,j):
        #マンハッタン距離で逆重み付けする
        return w/2+h/2 - abs(w/4-i) - abs(h/4-j)

    #画像の対象範囲ないのpixelの平均距離を取得する
    def get_average_distance(self, x, y, w, h, image=None):
        self.depth_valid_ratio = 0.0
        self.depth_median = None
        self.depth_std = None
        depth = self.get_depth_image()
        if depth is None:
            return None
        # ここから追加
        if self.show_aligned_depth and image is not None:

            depth_vis = np.clip(
                depth / 3.0 * 255,
                0,
                255
            ).astype(np.uint8)

            depth_vis = cv2.applyColorMap(
                depth_vis,
                cv2.COLORMAP_JET
            )

            valid = depth > 0

            overlay = image.copy()

            blended = cv2.addWeighted(
                image, 0.5,
                depth_vis, 0.5,
                0
            )

            overlay[valid] = blended[valid]

            cv2.imshow("RGB-Depth Overlay", overlay)
        height, width = depth.shape
        #1. Depth参照領域を決定
        ratio = self.depth_roi_ratio
        x1 = max(0, int(x - w * ratio / 2))
        x2 = min(width, int(x + w * ratio / 2))
        y1 = max(0, int(y - h * ratio / 2))
        y2 = min(height, int(y + h * ratio / 2))
        if x1 >= x2 or y1 >= y2:
            return None
        roi = depth[y1:y2, x1:x2]
        #2. 有効なDepthを抽出
        valid_mask = (
            (roi > 0)
            & (roi >= self.depth_min_distance / 1000.0)
            & (roi <= self.depth_max_dinstace / 1000.0)
        )
        if not np.any(valid_mask):
            return None
        #3. Depth中央値の計算
        median = np.median(roi[valid_mask])
        self.depth_median = float(median)
        # 4. 外れ値除去
        inlier_mask = (valid_mask & (np.abs(roi - median) <= self.depth_outlier_threshold))
        self.depth_valid_ratio = (np.count_nonzero(inlier_mask) / roi.size)
        # 5. 中心重視の重み付け
        yy, xx = np.ogrid[y1:y2, x1:x2]
        weights = (w / 2 + h / 2 - np.abs(xx - x) - np.abs(yy - y))
        weights = np.maximum(weights, 0.0)
        # 6. デバッグ画像への描画
        if image is not None:
            self.draw_depth_filter(image,x1, y1, x2, y2,valid_mask,inlier_mask,weights)
        # 7. 有効データ数の確認
        if self.depth_valid_ratio < self.depth_min_valid_ratio:
            self.show_log("有効なDepthデータが少なすぎます","warn")
            return None
        # 8. 加重平均
        valid_weights = weights[inlier_mask]
        valid_depth = roi[inlier_mask]
        if np.sum(valid_weights) <= 0:
            return None
        distance = np.average(valid_depth,weights=valid_weights)
        self.depth_std = float(np.std(valid_depth))
        return float(distance)

    def gamma_correction(self, image, gamma=2.1):
        table = np.array([((i / 255.0) ** gamma) * 255 for i in range(256)], dtype=np.uint8)
        return cv2.LUT(image, table)
    
    def clahe_correction(self, image):
        lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)

        clahe = cv2.createCLAHE(clipLimit=2.0,tileGridSize=(8, 8))
        l = clahe.apply(l)
        lab = cv2.merge((l, a, b))
        return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)

    def draw_depth_filter(self, image, x1, y1, x2, y2, valid_mask, inlier_mask, weights):
        roi = image[y1:y2, x1:x2]
        if roi.shape[:2] != weights.shape:
            return
        overlay = roi.copy()
        # Depth取得失敗：紫
        overlay[~valid_mask] = (180, 0, 180)
        # 外れ値：赤
        outlier_mask = valid_mask & ~inlier_mask
        overlay[outlier_mask] = (0, 0, 255)
        # 有効なDepth：重みに応じた緑色
        max_weight = np.max(weights)
        if max_weight > 0:
            normalized = np.clip(weights / max_weight * 255, 0, 255).astype(np.uint8)
            overlay[inlier_mask] = (0, 0, 0)
            overlay[:, :, 1][inlier_mask] = (normalized[inlier_mask])
        # 半透明で合成
        image[y1:y2, x1:x2] = cv2.addWeighted(roi, 0.45, overlay, 0.55, 0)
        # Depth参照領域
        cv2.rectangle(image, (x1, y1), (x2 - 1, y2 - 1), (255, 255, 255), 1)
        cv2.putText(image, f"Valid: {self.depth_valid_ratio:.1%}", (x1, y2 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.putText(image, f"Median: {self.depth_median:.3f}m", (x1, y2 + 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5,(0, 255, 0), 1)

    def draw_alignment_guides(self, image, target):
        if not RecogRobotConfig.show_alignment_guides:
            return image
        h, w = image.shape[:2]
        # 制御側と同じ画像幅を使用
        if self.camera_info_msg is None:
            return image
        if self.camera_info_msg.width != w:
            return image
        tolerance = StatusParameter.align_pixel
        # OpenCVの色指定はBGR
        colors = {"Bag": (255, 120, 0), "Gift": (0, 165, 255),}
        # 画像中央線
        center_x = w // 2
        cv2.line(image,(center_x, 0),(center_x, h - 1),(180, 180, 180),1,cv2.LINE_AA)
        for name in ("Bag", "Gift"):
            target_x = get_target_pixel(w, name)
            color = colors[name]
            if not 0 <= target_x < w:
                continue
            # 現在の制御対象かどうか
            active = name == target
            # 許容範囲
            left_x = max(0, target_x - tolerance)
            right_x = min(w - 1, target_x + tolerance)
            # 目標位置の縦線
            cv2.line(image, (target_x, 0), (target_x, h - 1), color, 3 if active else 1, cv2.LINE_AA)
            # 許容範囲の境界線
            for x in (left_x, right_x):
                cv2.line(image, (x, 0), (x, h - 1), color, 1, cv2.LINE_AA)
            # 画面下部にラベルを表示
            text = f"{name}: {target_x} +/-{tolerance}"
            if active:
                text += " [ACTIVE]"
            font = cv2.FONT_HERSHEY_SIMPLEX
            font_scale = 0.5
            thickness = 1
            (text_w, text_h), _ = cv2.getTextSize(text, font, font_scale, thickness)
            text_x = max(0, min(target_x - text_w // 2, w - text_w - 5))
            text_y = h - (40 if name == "Bag" else 15)
            # ラベル背景
            cv2.rectangle(image, (text_x - 2, text_y - text_h - 4), (text_x + text_w + 2, text_y + 5), (30, 30, 30), -1)

            cv2.putText(image,text,(text_x, text_y),font,font_scale,color,thickness,cv2.LINE_AA)
        return image
    
    def draw_weight_map(self, image, weight_map):
        # 距離計算に使用されたピクセルのみ
        mask = weight_map > 0
        if not np.any(mask):
            return image
        min_weight = weight_map[mask].min()
        max_weight = weight_map[mask].max()
        # 0～255に正規化
        normalized = np.zeros_like(weight_map, dtype=np.uint8)
        if max_weight > min_weight:
            normalized[mask] = ((weight_map[mask] - min_weight) / (max_weight - min_weight)* 255).astype(np.uint8)
        else:
            normalized[mask] = 127
        # ヒートマップ生成
        heatmap = cv2.applyColorMap(normalized,cv2.COLORMAP_JET)
        # 元画像との合成
        alpha = 0.55
        blended = cv2.addWeighted(image, 1.0 - alpha,heatmap, alpha,0)
        # 距離計算に使用された領域だけ描画
        image[mask] = blended[mask]
        return image

    def format_distance(self, distance):
        if distance is None:
            return "取得失敗"
        return f"{distance:.2f}m"

    def draw_status(self, image, status, gift_distance, bag_distance):
        # 背景を暗くして文字を読みやすくする
        cv2.rectangle(image,(10, 10),(310, 125),(30, 30, 30),-1)
        # 描画内容
        texts = [
            f"STATUS: {status.name}",
            f"GIFT: {self.format_distance(gift_distance)}",
            f"BAG: {self.format_distance(bag_distance)}"
        ]
        for i, text in enumerate(texts):
            cv2.putText(image,text,(20, 40 + i * 35),cv2.FONT_HERSHEY_SIMPLEX,0.65,(0, 255, 0),2,cv2.LINE_AA)
        return image

    def draw_target_box(self, image, box):
        if box is None:
            return image
        x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
        track_id = (int(box.id[0].item()) if box.id is not None else -1)
        conf = float(box.conf[0].item())
        cv2.rectangle(image,(x1, y1),(x2, y2),(0, 255, 0),3)
        cv2.putText(image,f"TARGET ID:{track_id} CONF:{conf:.2f}",(x1, max(20, y1 - 25)),cv2.FONT_HERSHEY_SIMPLEX,0.6,(0, 255, 0),2)
        return image

    def recog_processor(self,camera_info_msg, camera_image_msg, camera_depth_msg,status,target = "Bag",process_keyboard=True):
        self.status = status
        self.camera_info_msg = camera_info_msg
        self.camera_image_msg = camera_image_msg
        self.camera_depth_msg = camera_depth_msg
        try:
            # 圧縮RGB画像をOpenCV形式に変換
            compressed = np.frombuffer(bytes(self.camera_image_msg.data),dtype=np.uint8)
            image = cv2.imdecode(compressed,cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("RGB画像の復元に失敗しました")
            if target == "Gift":
                inference_image = self.gamma_correction(image)
            else:
                inference_image = image
            #results = self.yolo_model.predict(source=image,verbose =False,conf=0.15)
            results = self.yolo_model.track(source=inference_image,persist=True,conf=RecogRobotConfig.recog_min_confidence,iou=0.4,tracker=RecogRobotConfig.tracker,verbose=False)
            self.yolo_result = results[0]
        except Exception as e:
            self.show_log(f"物体の位置推定に失敗しました: {e}","error")
            return None

        #カメラが使い物になるかを確認
        if not RealRobotConfig.debug_mode:
            if not self.check_image_depth_camera():
                return None
        #画像関連のcleanup
        image = results[0].plot()
        cv2.arrowedLine(image, (int(self.camera_info_msg.width/2),int(self.camera_info_msg.height/2)), (int(self.last_see_direction),int(self.camera_info_msg.height/2)), (0,0,255), thickness=3, line_type=cv2.LINE_8, shift=0, tipLength=0.1)
        self.check_object_clean_up()
        #オブジェクトの位置を確認
        self.check_object_pos_in_pixel()

        if target == "Gift":
            target_box = self.nearest_gift
        elif target == "Bag":
            target_box = self.nearest_bag
        else:
            raise ValueError(f"不明な認識対象: {target}")

        distance = -1.0
        if target_box != None:
            self.draw_target_box(image, target_box)
            xb, yb, wb, hb = target_box.xywh[0].tolist()
            self.pixel_average = xb
            self.last_see_direction = xb
            if RealRobotConfig.debug_mode == True:
                distance = self.get_debug_distance(target.capitalize())
            else:
                distance = self.get_average_distance(xb, yb, wb, hb,image = image)
            if target == "Gift":
                self.gift_distance = distance
            elif target == "Bag":
                self.bag_distance = distance
        else:
            if target == "Gift":
                self.gift_distance = distance
            elif target == "Bag":
                self.bag_distance = distance
        
        result = RecogData(self.gift_distance, self.bag_distance, self.pixel_average, self.last_see_direction)        
        self.show_log(f"gift: {self.format_distance(self.gift_distance)}, bag: {self.format_distance(self.bag_distance)}, pixel: {self.format_distance(self.pixel_average)}","info")
        """
        if RealRobotConfig.debug_mode == True:
            if self.nearest_gift != None:
                self.gift_distance = self.get_debug_distance("Gift")
            else;
                self.gift_distance = -1.0
            if self.nearest_bag != None:
                self.bag_distance = self.get_debug_distance("Bag")
            else:
                self.bag_distance = -1.0
        else:
            if self.nearest_gift != None and self.nearest_bag != None:
                xb, yb, wb, hb = self.nearest_gift.xywh[0].tolist()
                xg, yg, wg, hg = self.nearest_bag.xywh[0].tolist()
                self.gift_distance = self.get_average_distance(xb, yb, wb, hb)
                self.bag_distance = self.get_average_distance(xg, yg, wg, hg)
                self.pixel_average = (xb + xg)/2
                self.last_see_direction = self.pixel_average
                self.show_log(f"gift: {self.format_distance(self.gift_distance)}, "f"bag: {self.format_distance(self.bag_distance)}","info")
            elif self.nearest_gift is None and self.nearest_bag != None:
                self.show_log("giftが見つかりません","warn")
                xg, yg, wg, hg = self.nearest_bag.xywh[0].tolist()
                self.bag_distance = self.get_average_distance(xg, yg, wg, hg)
                self.pixel_average = xg
                self.last_see_direction = self.pixel_average
                self.gift_distance = -1.0
                self.show_log(f"gift: -1,bag:{self.format_distance(self.bag_distance)}","info")
            elif self.nearest_gift != None and self.nearest_bag is None:
                self.show_log("bagが見つかりません","warn")
                xg, yg, wg, hg = self.nearest_gift.xywh[0].tolist()
                self.gift_distance = self.get_average_distance(xg, yg, wg, hg)
                self.pixel_average = xg
                self.last_see_direction = self.pixel_average
                self.bag_distance = -1.0
                self.show_log(f"gift: {self.format_distance(self.gift_distance)},bag:-1","info")
            else:
                self.show_log("2つのオブジェクトが同時に検出されていません","warn")
                self.bag_distance = -1.0
                self.gift_distance = -1.0
                self.pixel_average = -1.0
        result = RecogData(self.gift_distance, self.bag_distance, self.pixel_average, self.last_see_direction)
        """
        self.draw_alignment_guides(image, target)
        self.draw_status(image,self.status,self.gift_distance,self.bag_distance)
        cv2.imshow("YOLO Detection", image)
        if process_keyboard:
            cv2.waitKey(1)
        return result

            

        