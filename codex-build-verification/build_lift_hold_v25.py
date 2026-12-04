"""Build both production projects in preserved V25 copies; no SWD or motor I/O."""
from pathlib import Path
import shutil,subprocess,json,hashlib,re,os,datetime
X=Path(__file__).resolve().parent;B=X.parent
pointer=X/'lift-hold-v25-current.json'
R=None
if pointer.exists():
    candidate=Path(json.loads(pointer.read_text(encoding='utf-8'))['root'])
    # A copied/committed local pointer must not send a clone's output back to
    # the original developer's build tree. A clone creates its own outputs.
    if candidate.parent.resolve()==X.resolve() and candidate.exists():R=candidate
if R is None:
    R=X/('lift-hold-v25-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    R.mkdir()
    pointer.write_text(json.dumps({'root':str(R)},ensure_ascii=False),encoding='utf-8')
F=R/'firmware';F.mkdir(exist_ok=True);manifest={};sources={}
for role in ('gimbal','chassis'):
    name='2026_Steer-Omni_infantry_'+role;source=B/name/name;dest=R/role
    def ignore(folder,names):
        omitted=[n for n in names if n in ['Steer-Omni_infantry_gimballll','.git']]
        if Path(folder).name=='MDK-ARM':omitted += [n for n in names if n=='Omnidirectional_Infantry']
        return omitted
    if not dest.exists():shutil.copytree(str(source),str(dest),ignore=ignore)
    else:
        for folder,dirs,files in os.walk(str(source)):
            dirs[:]=[d for d in dirs if d not in ['Steer-Omni_infantry_gimballll','.git','Omnidirectional_Infantry']]
            for filename in files:
                p=Path(folder)/filename
                if p.suffix.lower() in ('.c','.h','.s','.uvprojx'):
                    out=dest/p.relative_to(source);out.parent.mkdir(parents=True,exist_ok=True)
                    shutil.copy2(str(p),str(out))
    log=R/(role+'-build.log')
    subprocess.run(['D:/MDK5.36/UV4/UV4.exe','-b',str(dest/'MDK-ARM/Omnidirectional_Infantry.uvprojx'),'-j0','-o',str(log)],creationflags=0x08000000)
    text=log.read_text(errors='replace')
    print(role,'\n'.join(l for l in text.splitlines() if 'error:' in l.lower() or 'Error(s)' in l),flush=True)
    assert '0 Error(s)' in text,text[-4500:]
    for ext in ('hex','axf','map'):
        n=role+'-lift-hold-v25.'+ext
        shutil.copy2(str(dest/'MDK-ARM/Omnidirectional_Infantry'/('Omnidirectional_Infantry.'+ext)),str(F/n))
        manifest[n]=hashlib.sha256((F/n).read_bytes()).hexdigest()
    if role=='gimbal':
        mp=(F/'gimbal-lift-hold-v25.map').read_text(errors='replace')
        assert re.search(r'ER_IROM1 .*Max: 0x000a0000',mp,re.I),'Flash journal/calibration not reserved'
    for folder,dirs,files in os.walk(str(dest)):
        dirs[:]=[d for d in dirs if d not in ['Steer-Omni_infantry_gimballll','.git','Omnidirectional_Infantry']]
        for filename in files:
            p=Path(folder)/filename
            if p.suffix.lower() in ('.c','.h','.s','.uvprojx'):
                sources[role+'/'+p.relative_to(dest).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
(F/'sha256.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
(F/'source-sha256.json').write_text(json.dumps(sources,indent=2),encoding='utf-8')
print('V25 paired firmware built; protocol compatible with V24 chassis. No hardware actions.',flush=True)
