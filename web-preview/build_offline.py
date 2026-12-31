"""Pack this directory as a standalone browser demo. Python 3, no dependencies."""
from pathlib import Path
import base64
import json

root = Path(__file__).resolve().parent
html = (root / 'index.html').read_text(encoding='utf-8')
assets = {p.name: base64.b64encode(p.read_bytes()).decode('ascii')
          for p in sorted(root.iterdir()) if p.suffix.lower() == '.stl'}
for name in ['three.js', 'icons.js', 'app.js']:
    js = (root / name).read_text(encoding='utf-8')
    if name == 'app.js':
        assert 'await fetch(' in js
        loader = ('const assets=' + json.dumps(assets) + ';'
                  'const localFile=async n=>({arrayBuffer:async()=>'
                  'Uint8Array.from(atob(assets[n]),c=>c.charCodeAt(0)).buffer});')
        js = loader + js.replace('await fetch(', 'await localFile(')
    html = html.replace('<script src="' + name + '"></script>',
                        '<script>' + js.replace('</script>', r'<\/script>') + '</script>')
for p in sorted(root.glob('*.txt')):
    html += '<script type="text/plain">' + p.read_text(encoding='utf-8') + '</script>'
(root / 'FR10焊接工作站.html').write_text(html, encoding='utf-8')
