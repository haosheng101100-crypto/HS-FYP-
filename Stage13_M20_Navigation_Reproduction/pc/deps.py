import json, os, pathlib, shutil, subprocess, tempfile, sys, socket
root=pathlib.Path(__file__).resolve().parent
base=pathlib.Path(os.environ['E'])
dest=root/'deps'
if (dest/'.ready').exists():sys.exit()
try:socket.getaddrinfo('conda.anaconda.org',443)
except OSError:sys.exit('无法解析 conda.anaconda.org。请在可联网的 Ubuntu 本机终端运行此脚本。')
with tempfile.TemporaryDirectory(prefix='stage13-',dir='/tmp') as tmp:
    tmp=pathlib.Path(tmp)
    mm=[str(base.parent/'tools/micromamba'),'--no-rc','-r',str(tmp/'mamba')]
    probe=tmp/'probe'
    shutil.copytree(base/'conda-meta',probe/'conda-meta')
    env=dict(os.environ,CONDA_PKGS_DIRS=str(tmp/'pkgs'))
    # Solve against a metadata copy only. Do not modify the shared underlay.
    raw=subprocess.check_output(mm+['install','--dry-run','--json','--freeze-installed','-p',str(probe),'-c','robostack-jazzy','-c','conda-forge','ros2-cv-bridge','armadillo','glm'],env=env)
    plan=json.loads(raw)['actions']
    if plan.get('UNLINK'):sys.exit('依赖求解要求替换原环境中的包，已停止。')
    links=plan['LINK']
    if shutil.disk_usage(root).free < sum(x.get('size',0) for x in links)*4+850*1024**2:sys.exit('磁盘空间偏低，未安装。')
    spec=tmp/'delta.txt'
    spec.write_text('@EXPLICIT\n'+''.join(x['url']+'#'+x['md5']+'\n' for x in links))
    if dest.exists():sys.exit('依赖目录已存在但未通过检查，请检查 '+str(dest))
    subprocess.run(mm+['create','-y','-p',str(dest),'--file',str(spec)],env=env,check=True)
    (dest/'.ready').touch()
