"""Run with the ROS 2 Python environment and save outputs and a Markdown summary."""
from pathlib import Path

import nbformat
from nbclient import NotebookClient

folder = Path(__file__).resolve().parent
file = folder / 'slam.ipynb'
nb = nbformat.read(file, as_version=4)
nb.cells = [cell for cell in nb.cells if not cell.metadata.get('summary')]
NotebookClient(nb, timeout=600, resources={'metadata': {'path': str(folder)}}).execute()
report = nb.cells[-1].outputs[-1].data['text/markdown']
nb.cells[-1].outputs.clear()
nb.cells.append(nbformat.v4.new_markdown_cell(report, metadata={'summary': True}))
temp = file.with_suffix('.tmp')
nbformat.write(nb, temp)
temp.replace(file)
print(file)
