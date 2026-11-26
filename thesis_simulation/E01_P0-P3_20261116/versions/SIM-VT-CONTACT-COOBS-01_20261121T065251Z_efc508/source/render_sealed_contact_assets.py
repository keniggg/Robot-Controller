"""Select archived same-state views and call the original no-motion isolation launcher."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


def dispatch(root):
    audits=root/'audit'
    started = sorted(p for p in (root/'raw').glob('contact_attempt_*') if
                     (p/'observation_result.json').is_file())
    for p in started:
        if not (p/'isolation_result.json').is_file():
            raise ValueError('Wait for final isolated physics receipt')
    figures=root/'source/make_contact_coobs_figures.py'
    selection=audits/'contact_figure_selection.json'
    if not selection.is_file():
        subprocess.run([sys.executable,'-B',str(figures),'--root',str(root),'--select-only'],cwd=root,check=True)
    shots=json.loads(selection.read_bytes())
    if not shots:
        return
    if (root/'supervision/external_views/external_render_receipt.json').is_file():
        return
    renderer=root/'source/render_contact_external.py'
    launcher=root/'source/launch_contact_stage.py'
    pins=[selection]
    pins.extend(root/shot['state']['path'] for shot in shots)
    cmd=[sys.executable,'-B',str(launcher),'figure_external','--out','supervision/external_views',
         '--timeout','120','--cpus','0,1']
    for path in pins:
        cmd.extend(['--pin',str(path)])
    child=['--',str(renderer),'--root',str(root),'--request',str(selection)]
    subprocess.run(cmd+['--mode','plan']+child,cwd=root,check=True)
    subprocess.run(cmd+['--mode','run']+child,cwd=root,check=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    dispatch(p.parse_args().root.resolve(strict=True))
