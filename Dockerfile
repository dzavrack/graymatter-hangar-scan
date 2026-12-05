# Container for the website (server/app.py) + the whole pipeline.
# Works on Hugging Face Spaces (Docker SDK, listens on 7860), Fly.io, Render or any VPS:
#   docker build -t hangar-scan .   &&   docker run -p 7860:7860 hangar-scan   ->   http://localhost:7860
FROM python:3.12-slim

# Open3D needs these system libraries even without a screen (OpenGL, OpenMP, libusb: same as setup issue S2 on the Mac)
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libgomp1 libegl1 libx11-6 libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Hugging Face runs containers as user 1000; give that user the app folder (jobs/ is written at run time)
RUN useradd -m -u 1000 user
WORKDIR /app
COPY --chown=user requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY --chown=user . .
RUN mkdir -p jobs out && chown -R user /app
USER user

ENV PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8
EXPOSE 7860
CMD ["python", "-m", "uvicorn", "server.app:app", "--host", "0.0.0.0", "--port", "7860"]
