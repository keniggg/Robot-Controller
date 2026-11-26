from pathlib import Path
import tempfile
from input_custody import D,sha,save
from plot_timeline import draw
def main():
    fig=D/'figures'
    with tempfile.TemporaryDirectory(dir=fig) as tmp:
        draw(Path(tmp))
        for p in Path(tmp).rglob('F05*'):
            assert sha(p)==sha(fig/p.relative_to(tmp))
    out={}
    for i in range(1,6):
        start='F%02d'%i
        outputs=[]
        for sub in ('thesis_png','thesis_pdf','numerical_sources'):
            files=list((fig/sub).glob(start+'*'));assert len(files)==1
            outputs.extend(files)
        script=D/'source_snapshot'/('visibility_figures.py' if i<=3 else 'q2_plot.py' if i==4 else 'plot_timeline.py')
        out[start]=dict(script=str(script.relative_to(D)),script_sha256=sha(script),
            outputs={str(p.relative_to(D)):sha(p) for p in outputs})
    save(fig/'figure_manifest.json',dict(plots=out,original_exposure_hashes='audit/input_frames.csv',diagnostic_seal='audit/detector_prediction_seal.json',
        rebuild_evidence=['results/visibility/figure_manifest.json','results/q2/figure_receipt.json','F05 independently reproduced from numerical source within figure_manifest.py']))
    source_files=['configs/fixed_exposures.json','audit/input_gate.json','audit/inputs.csv','audit/detector_prediction_seal.json',
        'frame_manifest.csv','detector_stage_audit.csv','detector_candidates.csv','detection_score_vs_visibility.csv','contact_q2_pixel_audit.csv',
        'anchor_age_timeline.csv','latency_audit.csv','results/mechanisms_by_frame.csv','results/diagnostic_readback.json',
        'results/q2/offline_score_receipt.json','results/visibility/metric_provenance.json','figures/figure_manifest.json']
    save(D/'experiment_manifest.json',dict(task='SIM-VT-DETECTOR-DIAG-01',version=D.name,
        physical_sources=1,diagnostic_forwards=24,new_mujoco_steps=0,new_renders=0,new_physical_trials=0,hardware_connections=0,
        formal_M0_M6='HOLD',scope='offline diagnostic on frozen source frames',
        sources={n:sha(D/n) for n in source_files}))
if __name__=='__main__':main()
