# 文字選取物體：Grounding DINO + SAM 2

這是獨立單張影像測試，尚未接 RealSense、AnyGrasp 或手臂。Grounding DINO 根據英文描述找物體，接著釋放其 GPU 模型，再用 SAM 2.1 Tiny 產生每個物件的遮罩，減少同時使用的顯示記憶體。是否能在 RTX 3060 Laptop 6 GB 順利執行，尚待實測。

目前帳號無 Docker daemon 權限，以下指令需要 sudo 密碼。先在主機執行：

```bash
cd ~/grounded_sam2
sudo docker build -t grounded-sam2-test .
curl -L --fail -o checkpoints/sam2.1_hiera_tiny.pt https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt
```

將測試影像放到 `inputs/`，例如 `inputs/scene.jpg`。在主機執行（文字先用英文）：

```bash
cd ~/grounded_sam2
sudo docker run --rm --gpus all \
  -v "$PWD:/workspace" \
  -v "$PWD/hf-cache:/root/.cache/huggingface" \
  grounded-sam2-test --image /workspace/inputs/scene.jpg --text 'cup' \
  --output /workspace/outputs/cup-test
```

首次執行會從 Hugging Face 下載 Grounding DINO 模型，需網路。`outputs/cup-test/` 會包含標記偵測框的 `detections.png`、每個物件的二值遮罩 `mask_00.png` 等，以及含分數與座標的 `results.json`。多個同類物件時依偵測分數排序，必須人工確認對象與遮罩；沒有偵測到時程式返回非零，不輸出可用遮罩。請為每次執行指定不同輸出資料夾，避免與舊檔混淆。使用 sudo Docker 產生的檔案可能屬於 root。

如果回報 CUDA out of memory，先關閉其他使用 GPU 的程式，再嘗試較小影像；不能據此保證一定足夠。CUDA extension 刻意未編譯，部分小孔去除等後處理可能不可用。影像分割與安全夾取尚未驗證，不可直接用遮罩驅動手臂。程式和模型下載可能有各自授權條款。
