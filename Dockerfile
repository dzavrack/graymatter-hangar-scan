# Container for the website (server/app.py) + the whole pipeline.
# Works on Hugging Face Spaces (Docker SDK, listens on 7860), Fly.io, Render or any VPS:
#   docker build -t hangar-scan .   &&   docker run -p 7860:7860 hangar-scan   ->   http://localhost:7860
FROM python:3.12-bookworm

# Full Debian base (the slim one lacked libraries Open3D links to). Open3D also needs OpenGL, OpenMP and libusb (setup issue S2)
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libgomp1 libegl1 libx11-6 libusb-1.0-0 libidn2-0 \
    && rm -rf /var/lib/apt/lists/*

# Hugging Face runs containers as user 1000; give that user the app folder (jobs/ is written at run time)
RUN useradd -m -u 1000 user
WORKDIR /app
COPY --chown=user requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
# Fail the BUILD (not a judge's job) if Open3D is missing any system library: list what's missing, then import it
RUN D=$(python -c "import importlib.util, os; print(os.path.dirname(importlib.util.find_spec('open3d').origin))"); \
    for f in $(find "$D" -name "*.so*"); do ldd "$f" | grep "not found" | sed "s|^|MISSING for $(basename $f): |" || true; done; \
    python -c "import open3d; print('open3d', open3d.__version__, 'imports OK')"
COPY --chown=user . .
RUN mkdir -p jobs out && chown -R user /app
USER user

ENV PYTHONUNBUFFERED=1 OMP_NUM_THREADS=8
EXPOSE 7860
CMD ["python", "-m", "uvicorn", "server.app:app", "--host", "0.0.0.0", "--port", "7860"]
