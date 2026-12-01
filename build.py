"""Build the standalone index.html from src/ (inlines the physics and the CAD sketch)."""
import base64, pathlib
root = pathlib.Path(__file__).parent
html = (root / 'src/app.html').read_text()
sim = (root / 'src/sim.js').read_text()
img = 'data:image/jpeg;base64,' + base64.b64encode((root / 'src/cad.jpg').read_bytes()).decode()
(root / 'index.html').write_text(html.replace('/*SIM*/', sim).replace('CADURI', img))
print('wrote index.html')
