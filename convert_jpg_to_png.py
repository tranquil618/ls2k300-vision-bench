import os
import cv2

src_dir = "data"
dst_dir = "data_pgm"
os.makedirs(dst_dir, exist_ok=True)

W, H = 320, 240
count = 0

for idx in range(44):
    jpg_name = f"brick_{idx:04d}.jpg"
    src_path = os.path.join(src_dir, jpg_name)
    if not os.path.exists(src_path):
        print(f"[Skip] Not found: {src_path}")
        continue

    img = cv2.imread(src_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"[Error] Failed to decode: {src_path}")
        continue

    # 确保尺寸严格匹配代码中的 IMG_W=320, IMG_H=240
    if img.shape[1] != W or img.shape[0] != H:
        img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)

    pgm_path = os.path.join(dst_dir, f"brick_{idx:04d}.pgm")
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{W} {H}\n255\n".encode("ascii"))
        f.write(img.tobytes())
    count += 1

print(f"Done! Converted {count} frames to {dst_dir}/brick_0000.pgm ~ brick_{count-1:04d}.pgm")