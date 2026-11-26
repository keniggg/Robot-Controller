"""Two-view RGB feature matches; the initial pixel warp only aids descriptor scale/angle."""
import json
from pathlib import Path
from collections import defaultdict
import cv2
import numpy as np

cv2.setNumThreads(1)
here=Path(__file__).resolve().parent
frames=json.loads((here/'frames.json').read_text())
box_a=np.array([[222,230],[352,243],[350,280],[213,261]],np.float32)
box_b=np.array([[269,303],[455,249],[480,315],[292,360]],np.float32)
rough=cv2.getPerspectiveTransform(box_a,box_b)
# Bare table ROI intersections from the two RGB images exclude the computer, cable and foot.
table_a=np.array([[8,153],[398,58],[501,207],[631,442],[627,473],[12,474]],np.int32)
table_b=np.array([[9,16],[638,16],[638,473],[190,473],[8,335]],np.int32)
def project(H,x):
    a=cv2.perspectiveTransform(np.array(x,np.float64).reshape(-1,1,2),H)
    return a.reshape(-1,2)
def rgb(i):
    return cv2.imread(str(here/f'{i}_color.png'))
def maskpoly(quad):
    return cv2.fillPoly(np.zeros((489,653),np.uint8),[np.asarray(quad,np.int32)],255)
def class_masks(box,table):
    mask=maskpoly(box);outer=cv2.dilate(mask,np.ones((48,48),np.uint8))
    return mask,cv2.bitwise_and(maskpoly(table),255-outer)
def one(i,j):
    a,b=rgb(i),rgb(j)
    T=np.linalg.inv(frames[j]['T_base_optical'])@frames[i]['T_base_optical']
    K=np.array([[frames[i]['fx'],0,frames[i]['cx']],[0,frames[i]['fy'],frames[i]['cy']],[0,0,1.]])
    aMasks=class_masks(box_a,table_a); bMasks= class_masks(box_b,table_b)
    bw=cv2.warpPerspective(b,np.linalg.inv(rough),(653,489))
    bm=[cv2.warpPerspective(x,np.linalg.inv(rough),(653,489),flags=cv2.INTER_NEAREST) for x in bMasks]
    def features(img,mask):
        g=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY); a=cv2.createCLAHE(3.,(8,8)).apply(g)
        k,d=cv2.SIFT_create(nfeatures=2500,contrastThreshold=.006,edgeThreshold=10).detectAndCompute(a,mask)
        return np.array([t.pt for t in k]),d
    bf=cv2.BFMatcher()
    results={}
    for kclass,am,mb in zip(('target','table'),aMasks,bm):
        ap,ad=features(a,am);bp,bd=features(bw,mb)
        if len(ap)<5 or len(bp)<5:continue
        ab=bf.knnMatch(ad,bd,k=2);ba=bf.knnMatch(bd,ad,k=2)
        good=[(k.queryIdx,k.trainIdx) for k,l in ab if k.distance<.83*l.distance and
                ba[k.trainIdx][0].trainIdx==k.queryIdx and ba[k.trainIdx][0].distance<.83*ba[k.trainIdx][1].distance]
        if len(good)<4:results[kclass]={'ratio_matches':len(good)};continue
        x,y=zip(*good); u=ap[list(x)]; v=project(rough,bp[list(y)])
        _,unique=np.unique(np.rint(u/.5).astype(int),axis=0,return_index=True);u,v=u[unique],v[unique]
        if len(u)<4: results[kclass]={'ratio_matches':len(good)};continue
        H,inl=cv2.findHomography(u,v,cv2.USAC_MAGSAC,2.,maxIters=5000,confidence=.999)
        if H is None:results[kclass]={'ratio_matches':len(good)};continue
        keep=inl.ravel().astype(bool);a0,b0=u[keep],v[keep];hom=np.linalg.norm(project(H,a0)-b0,axis=1)
        t=T[:3,3];skew=np.array([[0,-t[2],t[1]],[t[2],0,-t[0]],[-t[1],t[0],0]])
        F=np.linalg.inv(K).T@skew@T[:3,:3]@np.linalg.inv(K)
        lines=np.c_[a0,np.ones(len(a0))]@F.T
        epi=(np.c_[b0,np.ones(len(b0))]*lines).sum(1)/np.linalg.norm(lines[:,:2],axis=1)
        solutions=cv2.decomposeHomographyMat(H,K)
        tilts=[np.degrees(np.linalg.norm(cv2.Rodrigues(r@T[:3,:3].T)[0])) for r in solutions[1]]
        result=dict(ratio_matches=len(good),unique_matches=len(u),homography_inliers=len(a0),source=a0,destination=b0,H=H,
                    image_hull_px2=cv2.contourArea(cv2.convexHull(a0.astype(np.float32))), spans=np.ptp(a0,axis=0),
                    homography_residual_q=np.percentile(hom,[0,50,90,100]),epipolar_signed_q=np.percentile(epi,[0,25,50,75,100]),
                    homography_rotations_delta_deg=tilts)
        results[kclass]=result
    return results
def plain(x):
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    raise TypeError
if __name__=='__main__':
    outputs={}
    for i in range(3):
        for j in range(3,6):
            result=one(i,j);outputs[f'{i}-{j}']=result
            print(i,j,{k: {kk:np.round(vv,2).tolist() for kk,vv in v.items() if kk in ('ratio_matches','homography_inliers','image_hull_px2','spans','homography_residual_q','epipolar_signed_q','homography_rotations_delta_deg')} for k,v in result.items()},flush=True)
    (here/'matches.json').write_text(json.dumps(outputs,default=plain)+'\n')
