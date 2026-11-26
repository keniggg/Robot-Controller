"""Test whether saved task views contain enough markers for a board-only recheck."""
from pathlib import Path
import hashlib,json
import cv2
import numpy as np
import rosbag
P=Path(__file__).resolve().parent
a=json.loads((P/'coverage.json').read_text())
record=Path(a['current_grasp'])/'keyframes.bag'
reference=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_handeye_resume_20261124t020357506458z/fixed_board_passive_20261124T025351461986Z/station.bag')
cv2.setNumThreads(1)
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
board=cv2.aruco.CharucoBoard((12,9),.015,.01125,dictionary)
board.setLegacyPattern(True)
det=cv2.aruco.ArucoDetector(dictionary)
det2=cv2.aruco.CharucoDetector(board)
def inspect(source):
    image=np.frombuffer(source.data,dtype=np.uint8).reshape(source.height,source.step)[:,:source.width*3].reshape(source.height,source.width,3)
    gray=cv2.cvtColor(image,{'bgr8':cv2.COLOR_BGR2GRAY,'rgb8':cv2.COLOR_RGB2GRAY}[source.encoding])
    counts=[]
    for scale in (1.,3.):
        pixels=gray if scale==1 else cv2.resize(gray,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
        markers,ids,_=det.detectMarkers(pixels)
        found=det2.detectBoard(pixels)
        counts.append(dict(scale=scale, marker_ids=[] if ids is None else ids.flatten().tolist(),charuco_corners=0 if found[1] is None else len(found[1])))
    return dict(stamp_ns=source.header.stamp.to_nsec(),rgb_sha256=hashlib.sha256(source.data).hexdigest(),counts=counts)
times={'initial':np.linspace(1795504134.3,1795504141.8,6),'reached':np.linspace(1795504208.,1795504223.,6)}
rows={k:[] for k in times}
with rosbag.Bag(str(record)) as bag:
    for topic,msg,rec in bag.read_messages(topics=['/supervisor/camera/color/image_raw']):
        t=msg.header.stamp.to_sec()
        for k,targets in times.items():
            n=len(rows[k])
            if n<len(targets) and targets[n]<=t<=targets[n]+1.:
                rows[k].append(inspect(msg))
with rosbag.Bag(str(reference)) as bag:
    for _,m,_ in bag.read_messages(topics=['/supervisor/camera/color/image_raw']):
        if m.header.stamp.to_nsec()==1795488835274170875:
            rows['heldout_known_board_positive_control']=[inspect(m)]
            break
assert len(rows['initial'])==6 and len(rows['reached'])==6
assert max(v['charuco_corners'] for v in rows['heldout_known_board_positive_control'][0]['counts'])>=35
report=dict(record=str(record),control=str(reference),marker_board='Original layout DICT_5X5_100, ChArUco 12x9 legacy 15mm/11.25mm',
      purpose='Independent offline marker-presence check on selected frames. No fitting and no PnP from target-only RGB.',opencv=cv2.__version__,rows=rows)
(P/'rgb_marker_check.json').write_text(json.dumps(report,indent=2))
for k,group in rows.items():print(k,[(max(len(r['marker_ids']) for r in g['counts']),max(r['charuco_corners'] for r in g['counts'])) for g in group])
