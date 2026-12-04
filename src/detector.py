"""Grounding DINO open-vocabulary detector, isolated from ROS and actuation."""
import time
from pathlib import Path
import torch
from PIL import Image
from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection

ROOT = Path(__file__).resolve().parent


def normalize_prompt(prompt):
    prompt = prompt.strip().lower()
    # Explicit small phrase mapping, not a general Chinese translation model.
    shortcuts = {'蓝色方块': 'blue cube', '蓝色小块': 'blue block',
                 '红色方块': 'red cube', '红色小块': 'red block',
                 '绿色方块': 'green cube', '绿色小块': 'green block',
                 '椅子': 'chair', '瓶子': 'bottle', '收纳盒': 'storage box'}
    for chinese, english in shortcuts.items():
        prompt = prompt.replace(chinese, english)
    prompt = prompt.replace('。', '.').replace('，', '.').replace('、', '.')
    if any('\u4e00' <= character <= '\u9fff' for character in prompt):
        raise ValueError('请使用英文目标描述；已支持的中文快捷词包括蓝色方块、红色方块、绿色方块。')
    if not prompt:
        raise ValueError('Enter an English object description, e.g. blue cube.')
    return prompt if prompt.endswith('.') else prompt + '.'


class Detector:
    def __init__(self, model=None, device='auto'):
        self.device = ('cuda' if torch.cuda.is_available() else 'cpu') if device == 'auto' else device
        if self.device == 'cpu':
            torch.set_num_threads(4)
        self.model_path = str(model or ROOT / 'models/grounding-dino-tiny')
        self.processor = AutoProcessor.from_pretrained(self.model_path, local_files_only=True)
        self.model = AutoModelForZeroShotObjectDetection.from_pretrained(
            self.model_path, local_files_only=True).to(self.device).eval()

    def predict(self, bgr, prompt, box_threshold=0.3, text_threshold=0.25):
        image = Image.fromarray(bgr[:, :, ::-1].copy())
        prompt = normalize_prompt(prompt)
        inputs = self.processor(images=image, text=prompt, return_tensors='pt').to(self.device)
        started = time.perf_counter()
        with torch.inference_mode():
            outputs = self.model(**inputs)
        result = self.processor.post_process_grounded_object_detection(
            outputs, inputs.input_ids, threshold=box_threshold, text_threshold=text_threshold,
            target_sizes=[(image.height, image.width)])[0]
        elapsed = time.perf_counter() - started
        labels = result['text_labels'] if 'text_labels' in result else result['labels']
        detections = [dict(box_xyxy=[float(v) for v in box], score=float(score), label=str(label),
                           detector='GroundingDINO')
                      for box, score, label in zip(result['boxes'].cpu().tolist(), result['scores'].cpu().tolist(), labels)]
        return dict(prompt=prompt, device=self.device, inference_s=elapsed, detections=detections,
                    model='IDEA-Research/grounding-dino-tiny')


def main():
    import argparse
    import json
    import cv2
    parser = argparse.ArgumentParser()
    parser.add_argument('capture')
    parser.add_argument('--prompt', default='blue cube.')
    parser.add_argument('--box-threshold', type=float, default=.30)
    parser.add_argument('--device', default='auto')
    args = parser.parse_args()
    folder = Path(args.capture)
    bgr = cv2.imread(str(folder / 'rgb.png'))
    if bgr is None:
        raise FileNotFoundError(folder / 'rgb.png')
    result = Detector(device=args.device).predict(bgr, args.prompt, args.box_threshold)
    for i, detection in enumerate(result['detections']):
        x1, y1, x2, y2 = map(round, detection['box_xyxy'])
        cv2.rectangle(bgr, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(bgr, f"{i}: {detection['label']} {detection['score']:.2f}",
                    (x1, max(18, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1)
    cv2.imwrite(str(folder / 'grounding_dino.png'), bgr)
    (folder / 'detections.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
