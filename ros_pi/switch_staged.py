"""Pi-only file installer. Check by default; never starts or stops a node."""
import argparse
import hashlib
from pathlib import Path
import subprocess
import tempfile

ROOT = Path('/home/ubuntu')
LIVE = ROOT / 'ros_ws/src/blf_three_layer_1027_single/src/blf_three_layer_1027'
VERSIONS = {
    'A': ('l3_ab_20261215.FTTWAZ','62880dd7a7940ebbf63e8acf2e3c134d0964f0efd7b65f36da452a583d8b7b5a'),
    'B': ('l3_b_20261215.S2msfA','ba2db25b22fae7f14d6fd28d1ba237b764563cc0de72b8cd2d23cac97c385110'),
}
BASE = '0551565461a3a34e5d074768b952e0dae1311066b581d6bdfc76cc683fadaee7'
MODELS = {'models/KVL_seed42.npz':'664b202f2b5e2fa29b99d8a0e93b5217f0d7bf756ec71b148a33dc00324e9fb0',
          'models/norm_clean12.json':'195a2e4d760d088e5a4dbcd3796199e062977c2d3454e9c246390ce445ba6262'}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def install(version, apply):
    folder, expected = VERSIONS[version]
    files = dict(MODELS) if version=='B' else {}
    files['control_app.py'] = expected
    data = {name:(ROOT/folder/name).read_bytes() for name in files}
    for name,sha in files.items():
        if digest(data[name]) != sha:
            raise SystemExit('Staged hash mismatch: '+name)
        dest = LIVE/name
        if dest.is_symlink() or dest.parent.is_symlink():
            raise SystemExit('Unexpected symlink: '+name)
        if name in MODELS and dest.exists() and digest(dest.read_bytes()) != sha:
            raise SystemExit('Unexpected model: '+name)
    live = LIVE/'control_app.py'
    old = live.read_bytes()
    if digest(old) not in [BASE]+[v[1] for v in VERSIONS.values()]:
        raise SystemExit('Unrecognized installed version')
    print('current',digest(old),'target',expected)
    if not apply:
        return
    device = Path('/dev/ttySerial')
    if device.exists() and subprocess.run(['fuser','-s',str(device)]).returncode != 1:
        raise SystemExit('Serial device busy or check failed')
    backup = Path(tempfile.mkdtemp(prefix='l3_backup_',dir=ROOT))/'control_app.py'
    backup.write_bytes(old)
    backup.chmod(0o444)
    if backup.read_bytes()!=old:
        raise SystemExit('Backup verification failed')
    print('backup',backup)
    for name,raw in data.items():
        dest = LIVE/name
        if dest.exists() and dest.read_bytes()==raw:
            continue
        dest.parent.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
            prepared = Path(tmp)/dest.name
            prepared.write_bytes(raw)
            prepared.chmod(0o644)
            if prepared.read_bytes()!=raw or live.read_bytes()!=old:
                raise SystemExit('Write verification or concurrent edit failure')
            prepared.replace(dest)
    if digest(live.read_bytes()) != expected:
        raise SystemExit('Installed checksum mismatch')
    print('installed',version,expected)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('version',choices=VERSIONS)
    parser.add_argument('--apply',action='store_true')
    args = parser.parse_args()
    install(args.version,args.apply)
