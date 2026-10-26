from pathlib import Path
import xml.etree.ElementTree as ET
from PIL import Image
import vtracer
import numpy as np
from svglib.svglib import svg2rlg
from reportlab.pdfgen import canvas
from reportlab.graphics import renderPDF
from pypdf import PdfReader, PdfWriter
from pypdf.generic import NameObject, FloatObject

OUT=Path(__file__).resolve().parent
SRC=Path('C:/Users/korsh624/AppData/Local/Temp/codex-clipboard-cd7f60ba-5ede-4f4f-ba80-90cf734d095e.png')
im=Image.open(SRC).resize((1716,1284),Image.Resampling.LANCZOS)
a=np.array(im); original=a.copy()
gray=(a.max(2).astype(int)-a.min(2))<25; val=a.mean(2)
a[gray & (val>75)]=255; a[gray & (val<=75)]=0
a[1200:1284,0:380]=original[1200:1284,0:380]
trace_input=OUT/'trace_input.png'
Image.fromarray(a).quantize(colors=64).convert('RGB').save(trace_input)
w,h=im.size
svg=OUT/'polygon_8x6m.svg'
vtracer.convert_image_to_svg_py(str(trace_input),str(svg),colormode='color',hierarchical='stacked',mode='spline',filter_speckle=2,color_precision=6,layer_difference=16,corner_threshold=60,length_threshold=4,max_iterations=10,splice_threshold=45,path_precision=3)
tree=ET.parse(svg)
root=tree.getroot()
root.set('width','8000mm'); root.set('height','6000mm')
root.set('viewBox',f'0 0 {w} {h}')
root.set('preserveAspectRatio','none')
tree.write(svg,encoding='utf-8',xml_declaration=True)
# Render SVG at source coordinates, then apply exact independent physical scales.
root.set('width',str(w)); root.set('height',str(h))
temp=OUT/'source_units.svg'; tree.write(temp,encoding='utf-8',xml_declaration=True)
drawing=svg2rlg(str(temp))
mm=72/25.4
pw,ph=800*mm,600*mm
intermediate=OUT/'scale_1_10.pdf'
c=canvas.Canvas(str(intermediate),pagesize=(pw,ph),pageCompression=1)
c.setTitle('Polygon - 8000 x 6000 mm'); c.setAuthor('Vector reconstruction from supplied reference')
c.scale(pw/drawing.width,ph/drawing.height)
renderPDF.draw(drawing,c,0,0); c.showPage(); c.save()
r=PdfReader(intermediate); writer=PdfWriter()
page=r.pages[0]; page[NameObject('/UserUnit')]=FloatObject(10)
writer.add_page(page); writer.pdf_header=b'%PDF-1.7'
writer.add_metadata({'/Title':'Polygon - 8000 x 6000 mm - 1:1','/Subject':'Full vector artwork. UserUnit=10. Physical size 8 x 6 metres.'})
with open(OUT/'polygon_8x6m.pdf','wb') as f: writer.write(f)
temp.unlink(); intermediate.unlink()
p=PdfReader(OUT/'polygon_8x6m.pdf').pages[0]
assert abs(float(p.mediabox.width)*float(p['/UserUnit'])/mm-8000)<0.01
assert abs(float(p.mediabox.height)*float(p['/UserUnit'])/mm-6000)<0.01
assert '<image' not in svg.read_text(encoding='utf-8')
print(f'Source: {w}x{h}; paths: {len(root)}; PDF physical size: 8000 x 6000 mm; raster images: {len(p.images)}')
