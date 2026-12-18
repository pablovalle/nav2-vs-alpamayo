"""Catalog and installation for pedestrian models used by the video renderer."""

from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen


DEFAULT_AVATAR = 'rocketbox-arjun-smart'
DEFAULT_AVATAR_ROOT = 'assets/avatars'
CONTAINER_AVATAR_ROOT = '/avatar-assets'
AVATAR_ROOT_ENV = 'RCPT_AVATAR_ROOT'


@dataclass(frozen=True)
class AvatarAsset:
    filename: str
    sha256: str
    source: str
    license: str
    walk_clip: str
    idle_clip: str

    def verify(self, content):
        if sha256(content).hexdigest() != self.sha256:
            raise ValueError(f'{self.filename} does not match the avatar catalog checksum')

    def read(self, directory: Path) -> bytes:
        path = directory / self.filename
        if not path.is_file():
            raise FileNotFoundError(f'avatar asset {path} is missing. Run scripts/fetch_avatar.sh')
        content = path.read_bytes()
        self.verify(content)
        return content


AVATARS = {
    DEFAULT_AVATAR: AvatarAsset(
        filename='arjun_smart.glb',
        sha256='1112221255e1da4da05b5200f314694c98e37988f00937048a5cea1327debd32',
        source='https://raw.githubusercontent.com/memoriesrohit/avatar-studio/main/models/arjun_smart.glb',
        license='MIT (Microsoft Rocketbox, GLB conversion by Avatar Studio)',
        walk_clip='Walk',
        idle_clip='Idle',
    ),
}


def docker_avatar_options(workspace: Path, root: str, video: str) -> list[str]:
    if video == 'off':
        return []
    directory = (workspace / Path(root).expanduser()).resolve()
    options = ['--env', f'{AVATAR_ROOT_ENV}={CONTAINER_AVATAR_ROOT}']
    if directory.is_dir():
        options.extend(['--mount', f'type=bind,source={directory},target={CONTAINER_AVATAR_ROOT},readonly'])
    return options


def main(argv=None):
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('avatar', choices=AVATARS, nargs='?', default=DEFAULT_AVATAR)
    parser.add_argument('--directory', type=Path, default=Path(DEFAULT_AVATAR_ROOT))
    parser.add_argument('--from-file', type=Path, help='install a verified local copy')
    args = parser.parse_args(argv)
    asset = AVATARS[args.avatar]
    directory = args.directory.expanduser().resolve()
    destination = directory / asset.filename
    try:
        directory.mkdir(parents=True, exist_ok=True)
        if destination.exists():
            asset.read(directory)
        else:
            if args.from_file:
                content = args.from_file.expanduser().read_bytes()
            else:
                with urlopen(asset.source, timeout=30) as response:
                    content = response.read()
            asset.verify(content)
            temp_path = None
            try:
                with NamedTemporaryFile(dir=directory, delete=False) as temporary:
                    temp_path = Path(temporary.name)
                    temporary.write(content)
                temp_path.replace(destination)
            finally:
                if temp_path is not None:
                    temp_path.unlink(missing_ok=True)
        notice = Path(__file__).with_name('ROCKETBOX_LICENSE.txt')
        (directory / notice.name).write_bytes(notice.read_bytes())
    except (OSError, ValueError) as exc:
        parser.exit(2, f'Avatar installation error — {exc}\n')
    print(f'{args.avatar} installed at {destination}')


if __name__ == '__main__':
    main()
