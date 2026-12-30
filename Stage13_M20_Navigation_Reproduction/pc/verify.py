import hashlib,json,pathlib,sys,urllib.request
root=pathlib.Path(__file__).resolve().parent
rev=json.loads((root.parent/'source.json').read_text())['commit']
def digest(data):
    return hashlib.sha1(b'blob %d\0'%len(data)+data).hexdigest()
missing=[]
for name,sha in json.loads((root/'files.json').read_text()).items():
    p=root/'m20'/name
    if not p.exists() and name.endswith(('.mesh','.dae','.png')):
        if '--fetch' not in sys.argv:
            missing.append(name)
            continue
        url=f'https://raw.githubusercontent.com/wangfanxin/M20_webUI_navi/{rev}/ros2_m20pro_deploy/{name}'
        data=urllib.request.urlopen(url,timeout=60).read()
        if digest(data)!=sha:sys.exit('Unexpected asset: '+name)
        p.parent.mkdir(parents=True,exist_ok=True)
        p.write_bytes(data)
    if not p.is_file() or digest(p.read_bytes())!=sha:sys.exit('Missing or changed: '+name)
print('Verified local Git blobs at',rev,'pending visual assets:',len(missing))
