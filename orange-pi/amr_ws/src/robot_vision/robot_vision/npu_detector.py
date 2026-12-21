from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import cv2
import numpy as np


# ============================================================
# 1. CAU HINH MO HINH YOLO
# ============================================================

# Danh sach 4 nhan da duoc huan luyen.
# Thu tu cac nhan phai giong thu tu trong mo hinh NPU.
LABELS = (
    'pallet',
    'hang_a',
    'hang_b',
    'marker-red'
)

# Ba muc stride cua mo hinh YOLO.
#
# Stride 8  : luoi 80 x 80
# Stride 16 : luoi 40 x 40
# Stride 32 : luoi 20 x 20
#
# Moi o luoi duoc su dung de du doan doi tuong.
STRIDES = (8, 16, 32)


# ============================================================
# 2. LOP DIEU KHIEN NPU ALLWINNER A733
# ============================================================

class VpmDetector:
    """
    Nhan dien doi tuong bang YOLO tren NPU Allwinner A733.

    Chuong trinh suy luan:
        /opt/vpm_run/vpm_run

    Mo hinh:
        amr_best_6_pcq_a733.nb

    Dau vao:
        Anh RGB kich thuoc 640 x 640.

    Dau ra:
        6 tensor du doan cua mo hinh YOLO.

    Tensor 0, 1, 2:
        Toa do hop gioi han cua doi tuong.

    Tensor 3, 4, 5:
        Diem du doan cua 4 nhan.

    Cac buoc xu ly:
        1. Tien xu ly anh camera.
        2. Dua du lieu anh vao NPU.
        3. Doc ket qua suy luan.
        4. Giai ma toa do hop gioi han.
        5. Loc doi tuong theo do tin cay.
        6. Loai bo hop trung lap bang NMS.
        7. Tra ket qua cho node ROS 2.

    Luu y:
        File nay chi thuc hien nhan dien YOLO.

        Viec tinh tam loi vao pallet tu hai marker-red
        duoc thuc hien trong pallet_geometry.py.
    """

    # ========================================================
    # 3. KHOI TAO BO NHAN DIEN
    # ========================================================

    def __init__(
        self,
        model_path,
        conf=0.25,
        iou=0.45,
        timeout=30.0
    ):

        # Lay duong dan tuyet doi cua mo hinh NPU.
        self.model = Path(
            model_path
        ).expanduser().resolve()

        # Kiem tra file mo hinh co ton tai hay khong.
        if not self.model.is_file():
            raise FileNotFoundError(
                f'Khong tim thay mo hinh NPU: {self.model}'
            )

        # Duong dan chuong trinh suy luan VPM.
        self.binary = Path(
            '/opt/vpm_run/vpm_run'
        )

        # Kiem tra chuong trinh VPM.
        if not self.binary.is_file():
            raise FileNotFoundError(
                f'Khong tim thay VPM: {self.binary}'
            )

        # Nguong do tin cay de chap nhan doi tuong.
        self.conf = float(conf)

        # Nguong IoU de loai bo cac hop trung lap.
        self.iou = float(iou)

        # Thoi gian toi da cua mot lan chay NPU.
        self.timeout = float(timeout)

        # Tao thu muc tam rieng cho robot_vision.
        #
        # Muc dich:
        # - Luu anh dau vao dang nhi phan.
        # - Luu cac tensor dau ra.
        # - Luu file cau hinh VPM.
        #
        # Khong ghi de du lieu trong npu_tests/yolo26.
        self.work = Path(
            tempfile.mkdtemp(
                prefix='robot_vision_'
            )
        )

        # File anh RGB dau vao cua NPU.
        self.input = (
            self.work / 'input_rgb.dat'
        )

        # Khai bao 6 file tensor dau ra.
        self.outputs = [
            self.work / f'out{i}.dat'
            for i in range(6)
        ]

        # File cau hinh VPM.
        self.config = (
            self.work / 'sample.txt'
        )

        # Ghi file cau hinh.
        #
        # [network]: duong dan mo hinh NPU.
        # [input]  : duong dan du lieu anh.
        # [output] : duong dan 6 tensor dau ra.
        self.config.write_text(
            '[network]\n'
            + str(self.model)
            + '\n[input]\n'
            + str(self.input)
            + '\n[output]\n'
            + '\n'.join(
                map(str, self.outputs)
            )
            + '\n'
        )

    # ========================================================
    # 4. GIAI PHONG TAI NGUYEN
    # ========================================================

    def close(self):
        """
        Xoa thu muc tam sau khi dung chuong trinh.

        Khong xoa mo hinh NPU.
        Khong xoa anh camera goc.
        Khong xoa du lieu huan luyen YOLO.
        """

        shutil.rmtree(
            self.work,
            ignore_errors=True
        )

    # ========================================================
    # 5. THUAT TOAN NON-MAXIMUM SUPPRESSION
    # ========================================================

    @staticmethod
    def _nms(
        boxes,
        scores,
        threshold,
        keep_limit=100
    ):
        """
        Loai bo cac hop gioi han bi trung lap.

        boxes:
            Mang toa do [x1, y1, x2, y2].

        scores:
            Do tin cay cua tung hop.

        threshold:
            Nguong IoU de loc hop trung nhau.

        keep_limit:
            So luong hop toi da duoc giu lai.

        Ket qua:
            Danh sach chi so cac hop hop le.
        """

        # Sap xep theo do tin cay tu cao xuong thap.
        order = np.argsort(
            scores
        )[::-1]

        # Danh sach cac hop duoc giu lai.
        kept = []

        # Xu ly cho den khi het hop ung vien.
        while (
            order.size
            and len(kept) < keep_limit
        ):

            # Lay hop co do tin cay cao nhat.
            i = int(order[0])

            # Dua hop nay vao danh sach ket qua.
            kept.append(i)

            # Neu chi con mot hop thi ket thuc.
            if order.size == 1:
                break

            # Lay cac hop con lai de so sanh.
            rest = order[1:]

            # Tim toa do vung giao nhau giua cac hop.
            xx1 = np.maximum(
                boxes[i, 0],
                boxes[rest, 0]
            )

            yy1 = np.maximum(
                boxes[i, 1],
                boxes[rest, 1]
            )

            xx2 = np.minimum(
                boxes[i, 2],
                boxes[rest, 2]
            )

            yy2 = np.minimum(
                boxes[i, 3],
                boxes[rest, 3]
            )

            # Tinh dien tich vung giao nhau.
            inter = (
                np.maximum(
                    0,
                    xx2 - xx1
                )
                *
                np.maximum(
                    0,
                    yy2 - yy1
                )
            )

            # Dien tich cua hop dang duoc chon.
            area_a = (
                (boxes[i, 2] - boxes[i, 0])
                *
                (boxes[i, 3] - boxes[i, 1])
            )

            # Dien tich cua cac hop con lai.
            area_b = (
                (boxes[rest, 2] - boxes[rest, 0])
                *
                (boxes[rest, 3] - boxes[rest, 1])
            )

            # Tinh IoU giua cac hop.
            #
            # IoU = Dien tich giao / Dien tich hop
            #
            # IoU cang lon thi cac hop cang trung nhau.
            overlap = (
                inter
                /
                np.maximum(
                    area_a + area_b - inter,
                    1e-6
                )
            )

            # Chi giu cac hop co IoU nho hon
            # hoac bang nguong cho phep.
            order = rest[
                overlap <= threshold
            ]

        return kept

    # ========================================================
    # 6. HAM NHAN DIEN YOLO CHINH
    # ========================================================

    def detect(self, frame_bgr):
        """
        Nhan anh tu camera va thuc hien suy luan NPU.

        Dau vao:
            frame_bgr:
                Anh mau BGR do OpenCV cung cap.

        Dau ra:
            final:
                Danh sach doi tuong da nhan dien.

            pipeline_ms:
                Tong thoi gian xu ly tinh bang ms.
        """

        # Ghi lai thoi diem bat dau xu ly.
        start = time.monotonic()

        # Lay kich thuoc cua anh camera goc.
        height, width = frame_bgr.shape[:2]

        # ====================================================
        # BUOC 1: TIEN XU LY ANH CAMERA
        # ====================================================

        # Tinh ty le thu phong anh.
        #
        # Anh duoc dua ve khung 640 x 640.
        # Giu nguyen ty le de tranh lam meo doi tuong.
        scale = min(
            640.0 / width,
            640.0 / height
        )

        # Tinh kich thuoc anh sau thu phong.
        nw = round(
            width * scale
        )

        nh = round(
            height * scale
        )

        # Tinh phan dem ben trai.
        left = (
            640 - nw
        ) // 2

        # Tinh phan dem phia tren.
        top = (
            640 - nh
        ) // 2

        # Tao anh nen 640 x 640.
        #
        # Gia tri 114 la mau nen cua vung dem.
        canvas = np.full(
            (640, 640, 3),
            114,
            dtype=np.uint8
        )

        # Thu phong anh camera.
        resized = cv2.resize(
            frame_bgr,
            (nw, nh),
            interpolation=cv2.INTER_LINEAR
        )

        # Dua anh vao giua khung 640 x 640.
        canvas[
            top:top + nh,
            left:left + nw
        ] = resized

        # Chuyen anh tu BGR sang RGB.
        #
        # OpenCV doc anh dang BGR.
        # Mo hinh NPU hien tai su dung RGB.
        rgb = cv2.cvtColor(
            canvas,
            cv2.COLOR_BGR2RGB
        )

        # Ghi du lieu anh RGB thanh file nhi phan.
        self.input.write_bytes(
            rgb.tobytes()
        )

        # ====================================================
        # BUOC 2: XOA DU LIEU NPU CU
        # ====================================================

        # Xoa 6 tensor cua lan suy luan truoc.
        #
        # Neu khong xoa, chuong trinh co the
        # doc nham ket qua cua anh cu.
        for output in self.outputs:
            output.unlink(
                missing_ok=True
            )

        # ====================================================
        # BUOC 3: CHAY MO HINH TREN NPU A733
        # ====================================================

        # Tao lenh thuc thi VPM.
        #
        # -s : duong dan file cau hinh.
        # -l : so lan chay mo hinh.
        # -d : chi so thiet bi NPU.
        # -b : tuy chon da duoc kiem thu truoc do.
        cmd = [
            str(self.binary),
            '-s', str(self.config),
            '-l', '1',
            '-d', '0',
            '-b', '0',
            '--save_txt', '0',
            '--show_top5', '0'
        ]

        # Goi chuong trinh VPM de chay mo hinh.
        #
        # NPU thuc hien suy luan YOLO.
        # CPU thuc hien tien xu ly va hau xu ly.
        proc = subprocess.run(
            cmd,
            cwd=self.work,
            capture_output=True,
            text=True,
            timeout=self.timeout
        )

        # Lay thong bao tu chuong trinh VPM.
        log = (
            proc.stdout
            + '\n'
            + proc.stderr
        )

        # Kiem tra NPU da xu ly thanh cong chua.
        #
        # Chuoi "vpm run ret=0" cho biet
        # VPM da hoan thanh lan chay.
        if (
            proc.returncode != 0
            or 'vpm run ret=0' not in log
        ):
            raise RuntimeError(
                'Suy luan NPU that bai:\n'
                + log[-2000:]
            )

        # ====================================================
        # BUOC 4: DOC 6 TENSOR DAU RA
        # ====================================================

        # Danh sach toa do hop gioi han.
        all_boxes = []

        # Danh sach do tin cay.
        all_scores = []

        # Danh sach ma nhan doi tuong.
        all_classes = []

        # Xu ly lan luot 3 muc stride.
        for level, stride in enumerate(STRIDES):

            # Tinh kich thuoc luoi du doan.
            side = (
                640 // stride
            )

            # Tong so o luoi.
            count = (
                side * side
            )

            # Doc tensor du doan toa do.
            raw_box = np.fromfile(
                self.outputs[level],
                dtype='<f4'
            )

            # Doc tensor diem phan lop.
            raw_cls = np.fromfile(
                self.outputs[level + 3],
                dtype='<f4'
            )

            # Kiem tra so phan tu tensor.
            #
            # Moi o luoi co 4 gia tri toa do.
            # Moi o luoi co 4 gia tri phan lop.
            if (
                raw_box.size != 4 * count
                or raw_cls.size != 4 * count
            ):
                raise ValueError(
                    'Kich thuoc tensor khong hop le '
                    f'tai stride {stride}'
                )

            # Kiem tra du lieu khong chua NaN hoac Inf.
            if (
                not np.isfinite(raw_box).all()
                or not np.isfinite(raw_cls).all()
            ):
                raise ValueError(
                    'Tensor NPU chua NaN hoac Inf'
                )

            # Chuyen tensor toa do thanh mang 2 chieu.
            box = raw_box.reshape(
                4,
                count
            )

            # Chuyen tensor phan lop thanh mang 2 chieu.
            logits = raw_cls.reshape(
                4,
                count
            )

            # Chuyen logits sang xac suat bang Sigmoid.
            #
            # Ket qua nam trong khoang tu 0 den 1.
            prob = 1.0 / (
                1.0
                +
                np.exp(
                    -np.clip(
                        logits,
                        -50,
                        50
                    )
                )
            )

            # Xac dinh nhan co diem cao nhat tai moi o.
            class_ids = np.argmax(
                prob,
                axis=0
            )

            # Lay do tin cay cao nhat cua moi o.
            confidence = prob[
                class_ids,
                np.arange(count)
            ]

            # Loc cac o dat nguong do tin cay.
            chosen = np.flatnonzero(
                (confidence >= self.conf) & (class_ids != 3)
            )

            # Neu khong co doi tuong thi bo qua muc nay.
            if chosen.size == 0:
                continue

            # =================================================
            # BUOC 5: GIAI MA TOA DO HOP YOLO
            # =================================================

            # Tim vi tri hang va cot cua moi o luoi.
            gy, gx = np.divmod(
                chosen,
                side
            )

            # Tinh toa do goc tren ben trai.
            x1 = (
                (
                    gx + 0.5
                    - box[0, chosen]
                )
                * stride
                - left
            ) / scale

            y1 = (
                (
                    gy + 0.5
                    - box[1, chosen]
                )
                * stride
                - top
            ) / scale

            # Tinh toa do goc duoi ben phai.
            x2 = (
                (
                    gx + 0.5
                    + box[2, chosen]
                )
                * stride
                - left
            ) / scale

            y2 = (
                (
                    gy + 0.5
                    + box[3, chosen]
                )
                * stride
                - top
            ) / scale

            # Gioi han toa do trong pham vi anh goc.
            boxes = np.column_stack((
                np.clip(
                    x1, 0, width - 1
                ),
                np.clip(
                    y1, 0, height - 1
                ),
                np.clip(
                    x2, 0, width - 1
                ),
                np.clip(
                    y2, 0, height - 1
                )
            ))

            # Loai cac hop co chieu rong
            # hoac chieu cao khong hop le.
            valid = (
                (boxes[:, 2] > boxes[:, 0])
                &
                (boxes[:, 3] > boxes[:, 1])
            )

            # Luu cac hop gioi han hop le.
            all_boxes.extend(
                boxes[valid].tolist()
            )

            # Luu do tin cay tuong ung.
            all_scores.extend(
                confidence[
                    chosen
                ][valid].tolist()
            )

            # Luu ma nhan tuong ung.
            all_classes.extend(
                class_ids[
                    chosen
                ][valid].tolist()
            )

        # ====================================================
        # BUOC 6: LOC HOP TRUNG LAP THEO TUNG NHAN
        # ====================================================

        final = []

        # Chi chay NMS neu co hop du doan.
        if all_boxes:

            # Chuyen danh sach sang mang NumPy.
            boxes = np.asarray(
                all_boxes,
                dtype=np.float32
            )

            scores = np.asarray(
                all_scores,
                dtype=np.float32
            )

            classes = np.asarray(
                all_classes,
                dtype=np.int32
            )

            # Xu ly rieng tung loai doi tuong.
            for cls in range(3):  # Only pallet, hang_a and hang_b

                # Tim cac hop thuoc nhan dang xet.
                idx = np.flatnonzero(
                    classes == cls
                )

                # Bo qua neu nhan nay khong co doi tuong.
                if not idx.size:
                    continue

                # Loc hop trung lap bang NMS.
                selected = self._nms(
                    boxes[idx],
                    scores[idx],
                    self.iou
                )

                # Lay cac hop duoc chap nhan.
                for relative_index in selected:

                    i = int(
                        idx[relative_index]
                    )

                    # Tao thong tin nhan dien.
                    final.append({
                        'class_id': int(
                            classes[i]
                        ),

                        'label': LABELS[
                            int(classes[i])
                        ],

                        'confidence': round(
                            float(scores[i]),
                            4
                        ),

                        'bbox_xyxy': [
                            round(float(v), 1)
                            for v in boxes[i]
                        ]
                    })

            # Sap xep ket qua theo do tin cay giam dan.
            final.sort(
                key=lambda d: d['confidence'],
                reverse=True
            )

            # Gioi han toi da 100 doi tuong.
            final = final[:100]

        # ====================================================
        # BUOC 7: TINH THOI GIAN XU LY
        # ====================================================

        # Tinh tong thoi gian cua ca qua trinh:
        #
        # - Tien xu ly anh.
        # - Ghi du lieu dau vao.
        # - Chay NPU.
        # - Doc tensor.
        # - Giai ma YOLO.
        # - Loc NMS.
        #
        # Don vi: mili giay (ms).
        pipeline_ms = round(
            (
                time.monotonic() - start
            ) * 1000.0,
            1
        )

        # ====================================================
        # BUOC 8: TRA KET QUA CHO NODE ROS 2
        # ====================================================

        # final:
        #   Danh sach cac doi tuong nhan dien.
        #
        # pipeline_ms:
        #   Tong thoi gian xu ly mot anh.
        #
        # vision_node.py se su dung du lieu nay
        # de publish ket qua qua cac topic ROS 2.

        return final, pipeline_ms
