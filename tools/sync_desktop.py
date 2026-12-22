"""Offline deployment of a reviewed source archive. Never edits Git metadata or deletes extras."""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
from zipfile import ZipFile

NAME = 'AT_Wheel-Rail-Navigation_ws'
TARGET = Path('/home/lan/桌面/项目/轮轨') / NAME


def digest(data):
    return hashlib.sha256(data).hexdigest()


def state(path):
    if path.is_symlink():
        raise RuntimeError(f'拒绝写入符号链接 {path}')
    if not path.exists():
        return None
    return [digest(path.read_bytes()), path.stat().st_mode & 0o777]


def sync(archive, target, apply):
    if target.is_symlink() or target.resolve()!=target.absolute() or not target.is_dir():
        raise RuntimeError('请核对目标路径')
    updates = []
    conflicts = []
    with ZipFile(archive) as z:
        manifest = json.loads(z.read('sync_manifest.json'))
        for name, record in manifest.items():
            path = Path(name)
            if (path.is_absolute() or '..' in path.parts or
                    (name!='README.md' and path.parts[0] not in {'src','tools','docs'})):
                raise ValueError(name)
            dst = target / path
            if dst.resolve()!=dst.absolute():
                raise RuntimeError(f'目标路径存在链接 {dst}')
            blob = z.read(NAME+'/'+name)
            if digest(blob)!=record['after'][0]:
                raise RuntimeError(f'压缩包内容校验失败 {name}')
            now = state(dst)
            if now == record['after']:
                continue
            if now!=record['before']:
                conflicts.append(name)
            else:
                updates.append((name,now))
        if conflicts:
            raise RuntimeError('桌面文件在比对后有变化，未开始写入：'+'，'.join(conflicts))
        print('目标',target,'核对',len(manifest),'待更新',len(updates),
              '其中需备份',sum(old is not None for _,old in updates))
        if not updates or not apply:
            return
        backup=Path(tempfile.mkdtemp(prefix='轮轨同步备份_'+datetime.now().strftime('%Y%m%d_%H%M%S_'),
                                     dir=target.parent))
        print('备份',backup)
        for name,old in updates:
            if old is not None:
                saved=backup/name
                saved.parent.mkdir(parents=True,exist_ok=True)
                shutil.copy2(target/name,saved)
                if state(saved)!=old:
                    raise RuntimeError('备份不一致 '+name)
        (backup/'changes.json').write_text(json.dumps(updates,ensure_ascii=False,indent=2))
        changed=[]
        try:
            for name,old in updates:
                dst=target/name
                dst.parent.mkdir(parents=True,exist_ok=True)
                if dst.resolve()!=dst.absolute() or state(dst)!=old:
                    raise RuntimeError('写入前文件已变 '+name)
                with tempfile.NamedTemporaryFile(dir=dst.parent,delete=False) as temp:
                    temp.write(z.read(NAME+'/'+name))
                tmp=Path(temp.name)
                try:
                    tmp.chmod(manifest[name]['after'][1])
                    if state(tmp)!=manifest[name]['after']:
                        raise RuntimeError('临时文件校验失败 '+name)
                    if old is None:
                        os.link(tmp,dst)
                    else:
                        os.replace(tmp,dst)
                    changed.append((name,old))
                finally:
                    tmp.unlink(missing_ok=True)
            for name in manifest:
                if state(target/name)!=manifest[name]['after']:
                    raise RuntimeError('同步后校验失败 '+name)
        except BaseException:
            for name,old in reversed(changed):
                dst=target/name
                if state(dst)==manifest[name]['after']:
                    if old is None:
                        dst.unlink()
                    else:
                        shutil.copy2(backup/name,dst)
            raise
        print('同步并逐文件校验完成，原有构建目录和 Git 索引均未修改。')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--apply',action='store_true',help='备份并执行，默认只核对')
    p.add_argument('--target',type=Path,default=TARGET)
    args=p.parse_args()
    sync(Path(__file__).resolve().with_name('WheelRail_20261222_resilience.zip'),args.target,args.apply)
