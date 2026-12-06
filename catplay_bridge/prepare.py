"""Extract only terminal-action files to ignored local storage; retain archive hash."""
import argparse,hashlib,json,zipfile
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('archive',type=Path);p.add_argument('--output',type=Path,default=Path('catplay_bridge/.local/actions'));a=p.parse_args()
    if a.output.exists():raise FileExistsError('Use a new output directory; will not overwrite')
    prefix='rpo_catplay_final_20261205/rpo_terminal_actions/'
    with zipfile.ZipFile(a.archive) as z:
        selected=[n for n in z.namelist() if n.startswith(prefix) and not n.endswith('/')]
        if not selected:raise ValueError('Expected terminal actions absent')
        for name in selected:
            rel=Path(name[len(prefix):])
            if rel.is_absolute() or '..' in rel.parts:raise ValueError('Unsafe archive member')
            target=a.output/rel;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(z.read(name))
    print(json.dumps({'archive_sha256':hashlib.sha256(a.archive.read_bytes()).hexdigest(),'files':len(selected)}))
if __name__=='__main__':main()
