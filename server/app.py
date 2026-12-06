"""Website (Rule 6 / submission): upload an object STL -> the full simulated scan runs in the background ->
watch progress, open the 3D playback, download scan.ply.  ("background mode" from the Brief)

Run locally:   pip install -r requirements.txt
               uvicorn server.app:app --host 0.0.0.0 --port 8000      (from the project folder)
Then open http://localhost:8000

Each upload becomes a JOB folder jobs/<id>/ holding: object.stl, log.txt, the scan logs (step 9b),
scan.ply (step 10), viewer data. Jobs run one at a time (a queue), so two judges uploading at once
just wait in line. The STL is used exactly as uploaded (hangar frame, metres; millimetre files are
detected by size and scaled, same rule as scripts/try_object.py).

Boundary (Rule 7): this server only moves files around and starts the pipeline scripts. The object
STL is read by the simulator (sim/) and the scorer (eval/), never by the planner (autonomy/)."""
import os, sys, json, time, uuid, queue, threading, subprocess, struct
from pathlib import Path
from fastapi import FastAPI, UploadFile, File, HTTPException
from fastapi.responses import HTMLResponse, FileResponse, PlainTextResponse

ROOT = Path(__file__).resolve().parents[1]
JOBS = ROOT / "jobs"; JOBS.mkdir(exist_ok=True)
PY = sys.executable
app = FastAPI(title="GrayMatter Hangar Scan")
Q: "queue.Queue[str]" = queue.Queue()
MAX_MB = 200                                                         # largest STL accepted


def job_dir(jid: str) -> Path:
    d = JOBS / jid
    if not d.is_dir() or not jid.isalnum(): raise HTTPException(404, "no such job")
    return d


def set_status(d: Path, status: str, **kw):
    s = {"status": status, "time": time.time(), **kw}
    (d / "status.json").write_text(json.dumps(s))


def run(cmd, d: Path, log):
    """Run one pipeline step, appending its output to the job log. Raises if it fails."""
    log.write(f"\n$ {' '.join(map(str, cmd))}\n"); log.flush()
    r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    if r.returncode != 0: raise RuntimeError(f"step failed: {cmd[1]}")


def worker():
    """Background thread: takes jobs from the queue and runs the whole pipeline for each."""
    while True:
        jid = Q.get(); d = JOBS / jid
        try:
            with open(d / "log.txt", "a") as log:
                set_status(d, "scanning", step="perception, planning and simulated scan (step 9b)")
                run([PY, "scripts/step9b_test.py", "--stl", str(d / "object.stl"), "--out", str(d)], d, log)
                summ = json.loads((d / "summary9b_2cart.json").read_text()) if (d / "summary9b_2cart.json").exists() else {}
                if "refused" in summ:                                  # e.g. object too tall for the crane: clean stop, reason shown
                    set_status(d, "refused", error=summ["refused"]); continue   # (finally: still marks the job done)
                set_status(d, "merging", step="building scan.ply from all captures (step 10)")
                run([PY, "scripts/step10_merge.py", "--npz", str(d / "scan9b_2cart.npz"), "--stl", str(d / "object.stl"),
                     "--out", str(d)], d, log)
                set_status(d, "viewer", step="preparing the 3D playback")
                run([PY, "viewer/export.py", "--log", str(d / "viewer_log_2cart.json"), "--out", str(d / "viewer_data")], d, log)
            set_status(d, "done")
        except Exception as e:                                         # keep the server alive; show the error on the job page
            set_status(d, "failed", error=str(e))
        finally:
            Q.task_done()


threading.Thread(target=worker, daemon=True).start()


def stl_ok(path: Path) -> bool:
    """Cheap sanity check: binary STL with a plausible triangle count, or ASCII STL."""
    b = path.read_bytes()
    if b[:5] == b"solid" and b"facet" in b[:1000]: return True
    if len(b) < 84: return False
    n = struct.unpack("<I", b[80:84])[0]
    return len(b) >= 84 + 50 * n and n > 0


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>GrayMatter Hangar Scan</title>
<style>body{font-family:-apple-system,Helvetica,Arial,sans-serif;max-width:760px;margin:40px auto;padding:0 16px;color:#222}
.box{border:1px solid #ccc;border-radius:10px;padding:18px;margin:16px 0}button{font-size:15px;padding:8px 16px}
code{background:#f3f3f3;padding:1px 5px;border-radius:4px}</style></head><body>
<h1>Hangar scan simulation</h1>
<p>Upload an object STL (hangar frame, metres). The system finds it with fixed lidars, plans and simulates the
scan with a floor robot and a crane-hung arm (Zivid 2+ cameras tracked by Leica AT960 laser trackers), merges
the captures and returns <code>scan.ply</code>. A large aircraft takes roughly an hour of computing; small objects minutes.</p>
<div class="box"><form action="/upload" method="post" enctype="multipart/form-data">
<input type="file" name="file" accept=".stl" required> <button type="submit">Start scan</button></form></div>
<p>Jobs waiting: QUEUED</p></body></html>"""


@app.get("/", response_class=HTMLResponse)
def home():
    return PAGE.replace("QUEUED", str(Q.qsize()))


@app.post("/upload")
async def upload(file: UploadFile = File(...)):
    jid = uuid.uuid4().hex[:12]; d = JOBS / jid; d.mkdir()
    size = 0
    with open(d / "object.stl", "wb") as f:                          # stream to disk with a size limit
        while chunk := await file.read(1 << 20):
            size += len(chunk)
            if size > MAX_MB << 20: raise HTTPException(413, f"STL larger than {MAX_MB} MB")
            f.write(chunk)
    if not stl_ok(d / "object.stl"): raise HTTPException(400, "that does not look like an STL file")
    set_status(d, "queued", name=file.filename); Q.put(jid)
    return HTMLResponse(f'<meta http-equiv="refresh" content="0; url=/job/{jid}">')


@app.get("/job/{jid}", response_class=HTMLResponse)
def job(jid: str):
    d = job_dir(jid); s = json.loads((d / "status.json").read_text())
    log = (d / "log.txt").read_text()[-6000:] if (d / "log.txt").exists() else ""
    links = ""
    if s["status"] == "done":
        mb = (d / "scan.ply").stat().st_size / 1e6
        links = (f'<p><a href="/job/{jid}/scan.ply"><b>Download scan.ply</b></a> ({mb:,.0f} MB) · '
                 f'<a href="/job/{jid}/viewer/" target="_blank" rel="noopener">Open the 3D playback</a> · <a href="/job/{jid}/report">Reports</a></p>')
    refresh = "" if s["status"] in ("done", "failed", "refused") else '<meta http-equiv="refresh" content="15">'
    return f"""<!DOCTYPE html><html><head><meta charset="utf-8">{refresh}<title>Job {jid}</title>
<style>body{{font-family:-apple-system,Helvetica,Arial,sans-serif;max-width:900px;margin:30px auto;padding:0 16px}}
pre{{background:#111;color:#ddd;padding:12px;border-radius:8px;max-height:520px;overflow:auto;font-size:12px}}</style></head><body>
<h2>Job {jid}: {s['status'].upper()}</h2><p>{s.get('step', '')} {s.get('error', '')}</p>{links}
<p>This page refreshes itself every 15 s while the job runs.</p><pre>{log.replace('<', '&lt;')}</pre></body></html>"""


@app.get("/job/{jid}/scan.ply")
def ply(jid: str):
    p = job_dir(jid) / "scan.ply"
    if not p.exists(): raise HTTPException(404, "not ready yet")
    return FileResponse(p, filename="scan.ply", media_type="application/octet-stream")


@app.get("/job/{jid}/report", response_class=PlainTextResponse)
def report(jid: str):
    d = job_dir(jid); parts = [p.read_text() for p in sorted(d.glob("report*.txt"))]
    return "\n\n".join(parts) or "no report yet"


@app.get("/job/{jid}/viewer/data/{name}")
def viewer_data(jid: str, name: str):
    p = job_dir(jid) / "viewer_data" / Path(name).name               # Path(name).name: no directory escapes
    if not p.exists(): raise HTTPException(404)
    return FileResponse(p)


@app.get("/job/{jid}/viewer/{path:path}")
def viewer_static(jid: str, path: str):
    """The viewer page and its libraries/models (shared by all jobs); its data/ comes from the job above."""
    job_dir(jid)
    base = (ROOT / "viewer").resolve(); p = (base / (path or "index.html")).resolve()
    if base not in p.parents and p != base or not p.is_file(): raise HTTPException(404)
    return FileResponse(p)
