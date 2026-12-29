from pathlib import Path
import hashlib,json,trimesh
R=Path(__file__).resolve().parents[1]
for v in json.loads((R/'manifest.json').read_text(encoding='utf8'))['files']:
 p=R/v['path'];assert hashlib.sha256(p.read_bytes()).hexdigest()==v['sha256'],p
for p in (R/'printing').glob('*.stl'):
 m=trimesh.load_mesh(p,process=True);assert m.is_watertight and m.body_count==1
 assert abs(m.extents[2]-68)<.001
assert len(list((R/'printing').glob('*.stl')))==8
print('Manifest and eight 68 mm watertight single-body print files verified.')
