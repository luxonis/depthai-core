#!/usr/bin/env python3
"""Deterministic spatial-association node regression on an RVC4 device.
Run once with released 3.12.2, once with DEPTHAI_DEVICE_RVC4_FWP set to the patch.
Consumes each result before sending the next update, so this is not a rate test.
"""
import argparse,datetime,hashlib,json,math,os,pathlib,time
import depthai as dai
import numpy as np
p=argparse.ArgumentParser()
p.add_argument('--device',required=True)
p.add_argument('--output',required=True)
p.add_argument('--expected-version')
a=p.parse_args();out=pathlib.Path(a.output);out.mkdir(parents=True,exist_ok=True)
if a.expected_version is not None: assert dai.__version__==a.expected_version
checks={'outputs':0,'valid_spatial_observations':0,'finite_velocity_samples':0,'identity_checks':0}
identities={};expired_old=None;forced_old=None;expiry_seen=False;force_seen=False
with dai.Device(dai.DeviceInfo(a.device)) as device:
 device.readCalibration().eepromToJsonFile(str(out/'calibration.json'))
 (out/'metadata.json').write_text(json.dumps({'depthai':dai.__version__,'device':device.getDeviceId(),
  'fwp_override':os.environ.get('DEPTHAI_DEVICE_RVC4_FWP'),'configuration':{'spatial_association':True,'spatial_weight':.5,'spatial_distance_m':1.,'tracking_per_class':True,'id_policy':'UNIQUE_ID','lifespan':90},
  'note':'Synthetic SpatialImgDetections; device ObjectTracker and ImageManip; one result consumed per input.'},indent=2))
 with dai.Pipeline(device) as pipeline:
  tracker=pipeline.create(dai.node.ObjectTracker);tracker.setRunOnHost(False)
  tracker.setTrackerType(dai.TrackerType.ZERO_TERM_IMAGELESS)
  tracker.setTrackerIdAssignmentPolicy(dai.TrackerIdAssignmentPolicy.UNIQUE_ID)
  tracker.setMaxObjectsToTrack(200);tracker.setTrackletMaxLifespan(90)
  tracker.setTrackingPerClass(True);tracker.setSpatialAssociation(True)
  tracker.setSpatialAssociationWeight(.5);tracker.setSpatialDistanceThreshold(1.)
  tracker.setSpatialDepthAwareScale(.35)
  manip=pipeline.create(dai.node.ImageManip);manip.initialConfig.setFrameType(dai.ImgFrame.Type.BGR888p)
  manip.setMaxOutputFrameSize(320*320*3);manip.out.link(tracker.inputTrackerFrame)
  fq=manip.inputImage.createInputQueue();dfq=tracker.inputDetectionFrame.createInputQueue()
  dq=tracker.inputDetections.createInputQueue();cq=tracker.inputConfig.createInputQueue()
  oq=tracker.out.createOutputQueue(maxSize=1,blocking=False)
  pipeline.start();origin=dai.Clock.now();start=time.monotonic();pixels=np.zeros(320*320*3,dtype=np.uint8)
  with (out/'tracklets.jsonl').open('w',buffering=1) as log:
   for n in range(1000):
    if n==880:
     forced_old=identities[2];cfg=dai.ObjectTrackerConfig();cfg.forceRemoveIDs([forced_old]);cq.send(cfg)
    f=dai.ImgFrame();f.setType(dai.ImgFrame.Type.BGR888p);f.setWidth(320);f.setHeight(320)
    f.setTransformation(dai.ImgTransformation(320,320));f.setData(pixels)
    stamp=origin+datetime.timedelta(microseconds=n*16667)
    f.setTimestamp(stamp);f.setSequenceNum(n)
    detections=dai.SpatialImgDetections();detections.setTimestamp(stamp);detections.setSequenceNum(n)
    items=[]
    for i in range(4):
     if i==0 and (360<=n<375 or 540<=n<660 and n%2==1 or 690<=n<800): continue
     d=dai.SpatialImgDetection();d.label=i//2;d.confidence=.95
     shift=(1 if i%2==0 else -1)*.025*math.sin(n*.02)
     d.xmin=.3+shift;d.xmax=d.xmin+.2;d.ymin=.1+(i//2)*.5;d.ymax=d.ymin+.2
     d.spatialCoordinates=dai.Point3f(i%2*100+n*.5,i//2*100,2000+i%2*3000) if not 420<=n<480 else dai.Point3f()
     items.append(d)
    if n%2: items.reverse()
    detections.detections=items;fq.send(f);dfq.send(f);dq.send(detections)
    msg=oq.get(datetime.timedelta(seconds=10));assert msg is not None,('timeout',n)
    assert msg.getSequenceNum()==n,(n,msg.getSequenceNum())
    rows=[]
    for t in msg.tracklets:
     row={'id':t.id,'label':t.label,'age':t.age,'status':t.status.name,'roi':[t.roi.x,t.roi.y,t.roi.width,t.roi.height],
      'spatial':[t.spatialCoordinates.x,t.spatialCoordinates.y,t.spatialCoordinates.z],
      'velocity':None if t.velocity is None else [t.velocity.x,t.velocity.y,t.velocity.z],'speed':t.speed}
     rows.append(row)
     if row['velocity'] is not None:
      assert all(math.isfinite(x) for x in row['velocity']) and math.isfinite(t.speed),(n,row)
      checks['finite_velocity_samples']+=1
     if t.status.name in ('NEW','TRACKED') and t.spatialCoordinates.z>0:
      i=2*t.label+(1 if t.spatialCoordinates.z>3500 else 0)
      checks['valid_spatial_observations']+=1
      if i not in identities: identities[i]=t.id
      elif i==0 and n>=800 and not expiry_seen:
       assert t.id!=expired_old,('expired ID reused',n,t.id);identities[i]=t.id;expiry_seen=True
      elif i==2 and n>=880 and not force_seen:
       assert t.id!=forced_old,('forced ID reused',n,t.id);identities[i]=t.id;force_seen=True
      else:
       assert t.id==identities[i],('identity switch',n,i,identities,t.id)
       checks['identity_checks']+=1
    if n==689: expired_old=identities[0]
    log.write(json.dumps({'seq':n,'tracks':rows})+'\n');checks['outputs']+=1
    delay=start+(n+1)/60-time.monotonic()
    if delay>0:time.sleep(delay)
assert checks['outputs']==1000 and checks['identity_checks']>2000 and expiry_seen and force_seen,checks
result={**checks,'passed':True,'lifespan_expiry_new_id':expiry_seen,'force_remove_new_id':force_seen,'final_identity_map':identities}
(out/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
