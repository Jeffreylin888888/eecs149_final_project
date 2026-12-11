"""Visible cube-face geometry in image coordinates, never robot-frame pose.

A bright planar face is separated from shaded faces when possible. Brightness
alone does not establish which face is the top. No hidden edges are inferred.
"""
import cv2
import numpy as np


def _quad(mask):
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < 180:
        return None
    perimeter = cv2.arcLength(c, True)
    # Small raster/threshold spurs should not turn a planar face into five corners.
    # Require area agreement so circles/irregular blobs cannot become a fitted square.
    p = None
    for epsilon in (.025, .035, .045):
        candidate = cv2.approxPolyDP(cv2.convexHull(c), epsilon * perimeter, True)
        ratio = area / max(cv2.contourArea(candidate), 1)
        if len(candidate) == 4 and cv2.isContourConvex(candidate) and .90 <= ratio <= 1.12:
            p = candidate
            break
    if p is None:
        return None
    q = p[:, 0].astype(np.float32)
    lengths = np.linalg.norm(np.roll(q,-1,axis=0)-q,axis=1)
    if min(lengths) < 14 or max(lengths)/min(lengths) > 3:
        return None
    if area / max(cv2.contourArea(p), 1) < .90:
        return None
    # Consistent clockwise winding and image-topmost starting corner.
    center = q.mean(axis=0)
    q = q[np.argsort(np.arctan2(q[:,1]-center[1], q[:,0]-center[0]))]
    q = np.roll(q, -int(np.argmin(q[:,1])), axis=0)
    return q


def find_cube_faces(frame, model):
    # Fixed inference resolution keeps thresholds consistent and CPU work small.
    original_h, original_w = frame.shape[:2]
    if original_w != 640:
        resized = cv2.resize(frame, (640, round(original_h * 640 / original_w)))
        found = find_cube_faces(resized, model)
        sx, sy = original_w / 640, original_h / resized.shape[0]
        for b in found:
            b['u'], b['v'] = round(b['u'] * sx, 1), round(b['v'] * sy, 1)
            b['face_corners_px'] = (np.array(b['face_corners_px']) * [sx, sy]).round(1).tolist()
            b['box'] = b['face_corners_px']
            b['area_px'] = int(b['area_px'] * sx * sy)
        return found
    labels = model.label_image(frame)
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),(3,3),0)
    brightness = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[..., 2], (3,3), 0)
    height,width = gray.shape
    results=[]
    kernel=np.ones((3,3),np.uint8)
    # Actual image gradients support the fitted edges, rather than a bounding box.
    edges=cv2.Canny(gray,30,80)
    distance=cv2.distanceTransform(255-edges,cv2.DIST_L2,3)
    for k,color in enumerate(model.names):
        mask=np.uint8(labels==k+1)*255
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel)
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
        count,components,stats,_=cv2.connectedComponentsWithStats(mask)
        for i in range(1,count):
            x,y,w,h,area=stats[i]
            if (area < max(250,width*height*.0015) or area > width*height*.18
                    or x<=1 or y<=1 or x+w>=width-1 or y+h>=height-1):
                continue
            region=components==i
            values=brightness[region]
            threshold,_=cv2.threshold(values,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)
            bright=region & (brightness>threshold)
            fraction=bright.sum()/area
            split=(.20<fraction<.80 and float(values[values>threshold].mean()-values[values<=threshold].mean())>18)
            face=np.uint8(bright if split else region)*255
            face=cv2.morphologyEx(face,cv2.MORPH_CLOSE,kernel)
            q=_quad(face)
            if q is None:
                continue
            support=[]
            for a,b in zip(q,np.roll(q,-1,axis=0)):
                samples=np.linspace(a,b,60)[4:-4].round().astype(int)
                support.append(float(np.mean(distance[samples[:,1],samples[:,0]] <= max(3.0, width * .0045))))
            if min(support)<.65:
                continue
            vectors=np.roll(q,-1,axis=0)-q
            angles=np.degrees(np.arctan2(vectors[:,1],vectors[:,0]))
            # Select the most horizontal visible edge, deterministic modulo 90.
            canonical=(angles+45)%90-45
            chosen=int(np.argmin(np.abs((angles + 90) % 180 - 90)))
            angle=float(canonical[chosen])
            center=q.mean(axis=0)
            results.append({'color':color,'u':round(float(center[0]),1),'v':round(float(center[1]),1),
                'area_px':int(cv2.contourArea(q)), 'box':q.round(1).tolist(),
                'face_corners_px':q.round(1).tolist(), 'angle_deg':round(angle,1),
                'edge_angles_deg':np.round(angles,1).tolist(),
                'edge_support':np.round(support,2).tolist(),
                'geometry':'visible face; image coordinates only',
                'robot_pose_valid':False})
    return sorted(results,key=lambda b:-b['area_px'])


def draw_cube_faces(image, bricks):
    for brick in bricks:
        q=np.int32(brick['face_corners_px'])
        cv2.polylines(image,[q],True,(0,0,0),5,cv2.LINE_AA)
        cv2.polylines(image,[q],True,(0,255,255),2,cv2.LINE_AA)
        for j,p in enumerate(q):
            cv2.circle(image,tuple(p),4,(255,255,255),-1,cv2.LINE_AA)
            cv2.putText(image,str(j+1),tuple(p+np.array([5,-5])),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),3,cv2.LINE_AA)
            cv2.putText(image,str(j+1),tuple(p+np.array([5,-5])),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1,cv2.LINE_AA)
        center=(int(brick['u']),int(brick['v']))
        cv2.drawMarker(image,center,(255,255,255),cv2.MARKER_CROSS,12,1)
        label=f"{brick['color']} {brick['angle_deg']:+.1f}deg"
        anchor=(max(2,int(q[:,0].min())-10),max(65,int(q[:,1].min())-18))
        cv2.putText(image,label,anchor,cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,0),3,cv2.LINE_AA)
        cv2.putText(image,label,anchor,cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA)
    return image
