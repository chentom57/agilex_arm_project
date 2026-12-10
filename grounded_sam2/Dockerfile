FROM pytorch/pytorch:2.5.1-cuda12.1-cudnn9-runtime
ENV PYTHONUNBUFFERED=1 SAM2_BUILD_CUDA=0
RUN apt-get update && apt-get install -y --no-install-recommends git ca-certificates && rm -rf /var/lib/apt/lists/*
RUN python -m pip install --no-cache-dir 'numpy<2' 'transformers==4.49.0' 'pillow' 'hydra-core>=1.3.2' 'iopath>=0.1.10' 'tqdm' 'setuptools>=61' && \
    git clone https://github.com/facebookresearch/sam2.git /opt/sam2 && \
    git -C /opt/sam2 checkout 2b90b9f5ceec907a1c18123530e92e794ad901a4 && \
    cd /opt/sam2 && python -m pip install --no-cache-dir --no-build-isolation -e .
WORKDIR /workspace
COPY segment.py /opt/grounded/segment.py
ENTRYPOINT ["python", "/opt/grounded/segment.py"]
