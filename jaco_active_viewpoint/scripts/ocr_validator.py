#!/usr/bin/env python3
import re
from difflib import SequenceMatcher
import cv2
import pytesseract


class OCRValidator:
    def __init__(self, target_tokens, min_similarity=0.72):
        self.target_tokens = [t.upper() for t in target_tokens]
        self.min_similarity = float(min_similarity)
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))

    def _preprocess(self, bgr_img):
        h, w = bgr_img.shape[:2]
        crop = bgr_img[int(h * 0.15):int(h * 0.85), int(w * 0.15):int(w * 0.85)]
        up = cv2.resize(crop, None, fx=3.0, fy=3.0, interpolation=cv2.INTER_CUBIC)
        gray = cv2.cvtColor(up, cv2.COLOR_BGR2GRAY)
        return self.clahe.apply(gray)

    def _best_token_similarity(self, words, target):
        best = 0.0
        for w in words:
            score = SequenceMatcher(None, w, target).ratio()
            if score > best:
                best = score
        return best

    def evaluate(self, bgr_img):
        rotations = [
            (0, bgr_img),
            (90, cv2.rotate(bgr_img, cv2.ROTATE_90_CLOCKWISE)),
            (180, cv2.rotate(bgr_img, cv2.ROTATE_180)),
            (270, cv2.rotate(bgr_img, cv2.ROTATE_90_COUNTERCLOCKWISE)),
        ]

        best_result = {
            "success": False,
            "mean_similarity": 0.0,
            "token_scores": {},
            "angle_deg": 0,
            "raw_text": "",
        }

        for angle, img in rotations:
            proc = self._preprocess(img)
            raw = pytesseract.image_to_string(proc, config="--psm 6").upper()
            words = re.findall(r"[A-Z0-9]{4,}", raw)

            scores = {
                tok: round(self._best_token_similarity(words, tok), 3)
                for tok in self.target_tokens
            }
            mean_sim = sum(scores.values()) / max(len(scores), 1)

            if mean_sim > best_result["mean_similarity"]:
                best_result = {
                    "success": all(s >= self.min_similarity for s in scores.values()),
                    "mean_similarity": round(mean_sim, 3),
                    "token_scores": scores,
                    "angle_deg": angle,
                    "raw_text": " ".join(words),
                }
            if best_result["success"]:
                break

        return best_result
