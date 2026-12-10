"""Text-prompted single-image segmentation; detector and SAM run sequentially."""
import argparse
import gc
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
import torch
from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor
from sam2.build_sam import build_sam2
from sam2.sam2_image_predictor import SAM2ImagePredictor


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--image', required=True)
    parser.add_argument('--text', required=True, help='English object description, e.g. cup')
    parser.add_argument('--output', default='/workspace/outputs')
    parser.add_argument('--checkpoint', default='/workspace/checkpoints/sam2.1_hiera_tiny.pt')
    parser.add_argument('--threshold', type=float, default=0.35)
    args = parser.parse_args()
    if not torch.cuda.is_available():
        raise RuntimeError('CUDA GPU unavailable; check NVIDIA Container Toolkit and --gpus all')
    if not Path(args.checkpoint).is_file():
        raise FileNotFoundError(f'SAM 2 checkpoint missing: {args.checkpoint}')
    if not args.text.strip() or not 0 < args.threshold < 1:
        raise ValueError('Text must be nonempty and threshold between 0 and 1')
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    image = Image.open(args.image).convert('RGB')
    prompt = args.text.strip().lower().rstrip('.') + '.'
    model_id = 'IDEA-Research/grounding-dino-tiny'
    processor = AutoProcessor.from_pretrained(model_id)
    detector = AutoModelForZeroShotObjectDetection.from_pretrained(model_id).to('cuda').eval()
    with torch.inference_mode():
        inputs = processor(images=image, text=prompt, return_tensors='pt').to('cuda')
        detections = detector(**inputs)
        result = processor.post_process_grounded_object_detection(
            detections, inputs.input_ids, threshold=args.threshold,
            text_threshold=0.25, target_sizes=[(image.height, image.width)])[0]
    boxes = result['boxes'].detach().cpu().numpy()
    scores = result['scores'].detach().cpu().numpy()
    del detector, detections, inputs, result, processor
    gc.collect()
    torch.cuda.empty_cache()
    if len(boxes) == 0:
        print('No objects detected; try a different English description or threshold.')
        return 2
    order = np.argsort(scores)[::-1]
    boxes, scores = boxes[order], scores[order]
    model = build_sam2('configs/sam2.1/sam2.1_hiera_t.yaml', args.checkpoint, device='cuda')
    predictor = SAM2ImagePredictor(model)
    predictor.set_image(np.asarray(image))
    preview = image.copy()
    draw = ImageDraw.Draw(preview)
    items = []
    with torch.inference_mode():
        for index, (box, score) in enumerate(zip(boxes, scores)):
            masks, _, _ = predictor.predict(box=box, multimask_output=False)
            mask = np.asarray(masks).reshape(-1, image.height, image.width)[0].astype(bool)
            filename = f'mask_{index:02d}.png'
            Image.fromarray(mask.astype(np.uint8) * 255).save(output / filename)
            draw.rectangle([float(x) for x in box], outline='red', width=3)
            draw.text((float(box[0]), float(box[1])), f'{index} {float(score):.2f}', fill='red')
            items.append({'index': index, 'detector_score': float(score), 'box_xyxy': box.tolist(), 'mask': filename})
    preview.save(output / 'detections.png')
    (output / 'results.json').write_text(json.dumps({'prompt': prompt, 'image': args.image, 'detections': items}, indent=2))
    print(f'Saved {len(items)} masks and detections to {output}; inspect detections.png and masks before use.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
