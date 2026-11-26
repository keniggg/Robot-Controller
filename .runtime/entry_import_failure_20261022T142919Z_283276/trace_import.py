import runpy,sys,traceback
ENTRY='/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/depth_stage_camera_entry_20261022.py'
ns=runpy.run_path(ENTRY,run_name='_preflight_trace_wrapper')
original=ns['main'].__globals__['_preflight_report']
def report(*args):
 try:return original(*args)
 except Exception:
  traceback.print_exc()
  raise
ns['main'].__globals__['_preflight_report']=report
sys.argv=[ENTRY,'--plan','/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/depth_stage_probe_validation_r1/entry_import_failure_20261022T142919Z_283276/plan.json','--sha256','95270bbb88a5cac3b5041a9981368f37a57e03a1346132be763abeba504fddb1','--restored','--preflight-only']
sys.exit(ns['main']())
