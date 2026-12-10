#!/usr/bin/env python3
import os
import cv2
import numpy as np

OUT_DIR = "/root/catkin_ws/src/jaco_sim/models/caixa_micofenolato/materials/textures"
os.makedirs(OUT_DIR, exist_ok=True)

# Textura 1024x700 (proporcao ~13x9 cm), fundo fosco claro e alto contraste para OCR
img = np.full((700, 1024, 3), 245, dtype=np.uint8)

# Faixa lateral azul institucional (comum em genericos/hospitalares)
cv2.rectangle(img, (0, 0), (1024, 95), (160, 90, 20), -1)
cv2.putText(img, "MEDICAMENTO GENERICO", (40, 62),
            cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 255, 255), 3, cv2.LINE_AA)

# Nome principal do principio ativo
cv2.putText(img, "MICOFENOLATO", (45, 240),
            cv2.FONT_HERSHEY_SIMPLEX, 2.7, (20, 20, 20), 6, cv2.LINE_AA)
cv2.putText(img, "DE MOFETILA", (45, 340),
            cv2.FONT_HERSHEY_SIMPLEX, 2.5, (20, 20, 20), 6, cv2.LINE_AA)
cv2.putText(img, "500 mg", (45, 445),
            cv2.FONT_HERSHEY_SIMPLEX, 2.1, (40, 40, 40), 5, cv2.LINE_AA)
cv2.putText(img, "50 comprimidos revestidos - Uso Oral", (45, 515),
            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (60, 60, 60), 2, cv2.LINE_AA)

# Tarja vermelha inferior
cv2.rectangle(img, (0, 580), (1024, 700), (35, 35, 200), -1)
cv2.putText(img, "VENDA SOB PRESCRICAO MEDICA", (110, 655),
            cv2.FONT_HERSHEY_SIMPLEX, 1.4, (255, 255, 255), 3, cv2.LINE_AA)

out_path = os.path.join(OUT_DIR, "frente_micofenolato.png")
cv2.imwrite(out_path, img)
print(f"Textura gerada em: {out_path}")
