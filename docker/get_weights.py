"""Download the two public checkpoints at fixed revisions and register them as "main" for offline use."""
import pathlib

from huggingface_hub import snapshot_download

MODELS = {'IDEA-Research/grounding-dino-tiny': 'a2bb814dd30d776dcf7e30523b00659f4f141c71',
          'facebook/sam2.1-hiera-small': 'ee5bba1d82bb8749febdf90f45e84b687142ba03'}

for name, revision in MODELS.items():
    folder = pathlib.Path(snapshot_download(name, revision=revision, ignore_patterns=['*.bin']))
    ref = folder.parent.parent / 'refs' / 'main'
    ref.parent.mkdir(exist_ok=True)
    ref.write_text(revision, encoding='utf-8')
    print(name, folder)
