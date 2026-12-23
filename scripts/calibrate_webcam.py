#!/usr/bin/env python3
import argparse,csv,cv2,numpy as np,yaml
from pathlib import Path
def main():
    p=argparse.ArgumentParser();p.add_argument("--points",required=True);p.add_argument("--output",required=True)
    p.add_argument("--width",type=int,required=True);p.add_argument("--height",type=int,required=True);p.add_argument("--frame",default="map")
    p.add_argument("--max-error",type=float,required=True,help="team-approved maximum holdout error, meters")
    a=p.parse_args()
    with open(a.points) as f:rows=list(csv.DictReader(line for line in f if not line.startswith("#")))
    def coordinates(split):
        r=[x for x in rows if x["split"]==split]
        return np.array([[float(x["u"]),float(x["v"])] for x in r],dtype=float),np.array([[float(x["x_map"]),float(x["y_map"])] for x in r],dtype=float)
    uv,xy=coordinates("fit");cu,cy=coordinates("check")
    if len(uv)<4 or len(cu)<2:raise SystemExit("Need >=4 non-collinear fit and >=2 independent check points")
    if a.width<=0 or a.height<=0 or a.max_error<=0:raise SystemExit("Invalid dimensions or error threshold")
    H,_=cv2.findHomography(uv,xy,0)
    if H is None or not np.isfinite(H).all() or abs(np.linalg.det(H))<1e-12:raise SystemExit("Degenerate homography")
    predicted=cv2.perspectiveTransform(cu.reshape(-1,1,2),H).reshape(-1,2)
    errs=np.linalg.norm(predicted-cy,axis=1)
    roi=cv2.convexHull(uv.astype(np.float32)).reshape(-1,2)
    coverage=cv2.perspectiveTransform(roi.reshape(-1,1,2),H).reshape(-1,2)
    passed=bool(np.isfinite(errs).all() and errs.max()<=a.max_error)
    data=dict(validated=passed,frame_id=a.frame,image_width=a.width,image_height=a.height,homography=H.tolist(),pixel_roi=roi.tolist(),map_coverage=coverage.tolist(),check_errors_m=errs.tolist(),max_error_m=float(errs.max()))
    Path(a.output).write_text(yaml.safe_dump(data,sort_keys=False))
    print("PASS" if passed else "FAIL",data)
    if not passed:raise SystemExit(2)
if __name__=="__main__":main()
