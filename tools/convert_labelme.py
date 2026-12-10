from __future__ import annotations
import argparse, json, random, shutil
from pathlib import Path
from collections import Counter

CLASS_NAMES = ["guava", "disease_spot", "scab", "sunburn", "blossom_end_rot", "black_spot"]
ALIASES = {
 "fruit":"guava", "healthy":"guava", "guava":"guava", "番石榴":"guava", "果实":"guava", "水果":"guava",
 "anthracnose":"disease_spot", "disease spot":"disease_spot", "lesion":"disease_spot", "病斑":"disease_spot", "病害斑":"disease_spot",
 "scab":"scab", "疮痂":"scab", "疮痂病":"scab",
 "black spot":"black_spot", "blackspot":"black_spot", "黑斑":"black_spot",
 "sunburn":"sunburn", "sun burn":"sunburn", "日烧":"sunburn", "日灼":"sunburn",
 "blossom end rot":"blossom_end_rot", "styler end root":"blossom_end_rot", "stylar end rot":"blossom_end_rot",
 "styler_end_root":"blossom_end_rot", "stylar_end_rot":"blossom_end_rot", "stylar end root":"blossom_end_rot",
 "stylar_end_rot_disease":"blossom_end_rot", "花柱端腐病":"blossom_end_rot", "蒂腐":"blossom_end_rot"
}
EXTS={".jpg",".jpeg",".png",".bmp",".tif",".tiff",".webp"}

def canonical(label):
 return ALIASES.get(str(label).strip().lower().replace("-"," ").replace("_"," "), ALIASES.get(str(label).strip().lower()))

def convert_labelme(source_dirs, output_dir, val_ratio=.2, test_ratio=.1, seed=42):
 source_dirs=[Path(p) for p in source_dirs]
 output=Path(output_dir); records=[]; seen=set(); stats=Counter(); skipped=Counter()
 for root in source_dirs:
  for jp in sorted(root.rglob("*.json")):
   try: data=json.loads(jp.read_text(encoding="utf-8-sig"))
   except Exception: skipped["invalid_json"]+=1; continue
   image_name=data.get("imagePath") or (jp.stem+".jpg")
   ip=jp.parent / Path(image_name).name
   if not ip.is_file():
    candidates=[p for p in jp.parent.iterdir() if p.is_file() and p.stem==jp.stem and p.suffix.lower() in EXTS]
    ip=candidates[0] if candidates else None
   if ip is None or not ip.is_file(): skipped["missing_image"]+=1; continue
   key=(ip.resolve(), jp.stem)
   if key in seen: skipped["duplicate"]+=1; continue
   seen.add(key)
   width=int(data.get("imageWidth") or 0); height=int(data.get("imageHeight") or 0)
   if not width or not height:
    try:
     import cv2
     im=cv2.imread(str(ip)); height,width=im.shape[:2]
    except Exception: skipped["bad_image"]+=1; continue
   lines=[]
   for shape in data.get("shapes",[]):
    cls=canonical(shape.get("label",""))
    if cls is None: skipped["unknown_label"]+=1; continue
    pts=shape.get("points",[])
    if shape.get("shape_type") not in ("polygon","linestrip") or len(pts)<3: skipped["unsupported_shape"]+=1; continue
    vals=[]
    for point in pts:
     x=min(1,max(0,float(point[0])/width)); y=min(1,max(0,float(point[1])/height))
     vals.extend((x,y))
    if len(vals)>=6:
     cid=CLASS_NAMES.index(cls)
     lines.append(str(cid)+" "+" ".join(f"{v:.6f}" for v in vals)); stats[cls]+=1
   records.append((ip, lines, jp.stem))
 if not records: raise RuntimeError("没有找到可转换的 LabelMe 图片/JSON 配对，请确认 JSON 与图片在同一目录。")
 rng=random.Random(seed); rng.shuffle(records)
 n=len(records); ntest=round(n*test_ratio); nval=round(n*val_ratio)
 if n>=3:
  ntest=max(1,ntest) if test_ratio>0 else 0
  nval=max(1,nval) if val_ratio>0 else 0
  while ntest+nval>=n: 
   if nval: nval-=1
   elif ntest: ntest-=1
 splits={"test":records[:ntest],"val":records[ntest:ntest+nval],"train":records[ntest+nval:]}
 for split,items in splits.items():
  (output/"images"/split).mkdir(parents=True,exist_ok=True); (output/"labels"/split).mkdir(parents=True,exist_ok=True)
  for idx,(ip,lines,stem) in enumerate(items):
   # stable unique names prevent collisions across source folders
   name=f"{ip.parent.name}_{stem}_{idx}{ip.suffix.lower()}"
   shutil.copy2(ip,output/"images"/split/name)
   (output/"labels"/split/(Path(name).stem+".txt")).write_text("\n".join(lines),encoding="utf-8")
 yaml=["path: "+output.resolve().as_posix(),"train: images/train","val: images/val","test: images/test","names:"]+[f"  {i}: {name}" for i,name in enumerate(CLASS_NAMES)]
 (output/"data.yaml").write_text("\n".join(yaml)+"\n",encoding="utf-8")
 report={"images":n,"train":len(splits["train"]),"val":len(splits["val"]),"test":len(splits["test"]),"instances":dict(stats),"skipped":dict(skipped)}
 (output/"conversion_report.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
 return report

def main():
 p=argparse.ArgumentParser(description="LabelMe JSON to YOLOv8-Seg")
 p.add_argument("--sources",nargs="+",required=True); p.add_argument("--output",required=True)
 p.add_argument("--val-ratio",type=float,default=.2); p.add_argument("--test-ratio",type=float,default=.1); p.add_argument("--seed",type=int,default=42)
 a=p.parse_args()
 if a.val_ratio<0 or a.test_ratio<0 or a.val_ratio+a.test_ratio>=1: p.error("val/test比例必须非负且总和小于1")
 print(json.dumps(convert_labelme(a.sources,a.output,a.val_ratio,a.test_ratio,a.seed),ensure_ascii=False,indent=2))
if __name__=="__main__": main()
