"""Build the standalone index.html from src/ (inlines the physics)."""
import pathlib
root = pathlib.Path(__file__).parent
html = (root / 'src/app.html').read_text()
sim = (root / 'src/sim.js').read_text()
(root / 'index.html').write_text(html.replace('/*SIM*/', sim))
print('wrote index.html')
