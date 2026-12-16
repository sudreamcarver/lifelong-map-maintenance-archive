#!/usr/bin/env python3
"""Style archived PDF artifacts without reconstructing missing experimental logs.
Color operators, line dash and image palette change; path coordinates, text,
alpha, pixel positions and counts do not. Frozen input PDFs support reruns.
Run with uv --with pypdf --with pymupdf --with pillow.
"""
from pathlib import Path
import shutil,json,sys,hashlib
from pypdf import PdfReader,PdfWriter
from pypdf.generic import ContentStream,FloatObject,ArrayObject,NumberObject,NameObject,ByteStringObject
import fitz
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'paper/RAS/paper/figures'
SOURCE=OUT/'print_sources';SOURCE.mkdir(exist_ok=True)
STEMS=['fig05_controlled_lifecycle','fig05b_controlled_map_outputs','fig08_runtime_and_memory']
def close(c,hexcode):
 target=tuple(int(hexcode[i:i+2],16)/255 for i in (0,2,4))
 return max(abs(a-b) for a,b in zip(c,target))<.006
for stem in STEMS:
 if len(sys.argv)>1 and stem not in sys.argv[1:]:continue
 source=SOURCE/(stem+'.pdf')
 if not source.exists():shutil.copy2((OUT if stem==STEMS[0] else ROOT/'paper/figures')/(stem+'.pdf'),source)
 reader=PdfReader(source);writer=PdfWriter();writer.add_page(reader.pages[0]);page=writer.pages[0]
 stream=ContentStream(page.get_contents(),writer);ops=[]
 insert_before={};insert_after={}
 for idx,(a,o) in enumerate(stream.operations):
  if o!=b'TJ':continue
  label=''.join(v.decode('utf-16-be',errors='replace') if isinstance(v,bytes) else v if isinstance(v,str) else '' for v in a[0])
  cmidx=next((j for j in range(idx-1,max(-1,idx-12),-1) if stream.operations[j][1]==b'cm'),None)
  if label in ['(a)','(b)'] and stem!=STEMS[0] and cmidx is not None:
   stream.operations[cmidx][0][5]=FloatObject(float(stream.operations[cmidx][0][5])+10)
  if stem==STEMS[2] and label in ['(7-session median)','(representative runs)']:
   a[0]=ArrayObject()
  if stem==STEMS[2] and label in ['Controlled S3','LILocBench mixed']:
   mat=stream.operations[cmidx][0];oldx,oldy=float(mat[4]),float(mat[5])
   x=(65 if label=='Controlled S3' else 143)+(233.381053 if oldx>300 else 0)
   dx,dy=x-oldx,197-oldy
   mat[4]=FloatObject(x);mat[5]=FloatObject(197)
   end=next(j for j in range(cmidx-1,-1,-1) if stream.operations[j][1]==b'S')
   start=next(j for j in range(end-1,-1,-1) if stream.operations[j][1]==b'm')
   insert_before[start]=[([],b'q'),([NumberObject(1),NumberObject(0),NumberObject(0),NumberObject(1),FloatObject(dx),FloatObject(dy)],b'cm')]
   insert_after[end]=[([],b'Q')]
 expanded=[]
 for idx,op in enumerate(stream.operations):expanded.extend(insert_before.get(idx,[]));expanded.append(op);expanded.extend(insert_after.get(idx,[]))
 stream.operations=expanded
 geometry_before=[]
 for operands,op in stream.operations:
  if op in [b'm',b'l',b'c',b're']:geometry_before.append((list(operands),op))
  if op in [b'rg',b'RG']:
   c=tuple(float(x) for x in operands)
   if max(c)-min(c)>.12:
    dark=close(c,'D55E00') or close(c,'009E73') or close(c,'0072B2')
    v=.13 if dark else .5
    if stem=='fig08_runtime_and_memory':v=.13 if close(c,'0072B2') else .5
    operands=[FloatObject(v)]*3
    if op==b'RG':
     dashed=(stem==STEMS[0] and (close(c,'E69F00') or close(c,'7E57C2'))) or (stem==STEMS[2] and close(c,'D55E00')) or (stem==STEMS[1] and close(c,'009E73'))
     ops.append(([ArrayObject([NumberObject(4),NumberObject(2)]) if dashed else ArrayObject(),NumberObject(0)],b'd'))
   else:
    v=.2126*c[0]+.7152*c[1]+.0722*c[2]
    operands=[FloatObject(v)]*3
  ops.append((operands,op))
 stream.operations=ops;page.replace_contents(stream)
 palette=[]
 # Preserve the packed index stream and PNG predictor metadata verbatim.
 # Decoding low-bit-depth indexed images through page.images is unreliable here.
 for name,ref in page.get('/Resources',{}).get('/XObject',{}).items():
  obj=ref.get_object()
  if obj.get('/Subtype')!='/Image':continue
  cs=obj['/ColorSpace']
  assert cs[0]=='/Indexed' and cs[1]=='/DeviceRGB'
  lookup=cs[3].get_object()
  raw=bytes(lookup) if isinstance(lookup,bytes) else lookup.original_bytes
  before=hashlib.sha256(obj._data).hexdigest();mapped=[]
  for i in range(0,len(raw),3):
   r,g,b=raw[i:i+3]
   v=0 if max(r,g,b)-min(r,g,b)>10 else (80 if r<80 else (200 if r<200 else 255))
   mapped.extend([v,v,v])
  cs[3]=ByteStringObject(bytes(mapped))
  assert hashlib.sha256(obj._data).hexdigest()==before
  palette.append({'name':str(name),'width':int(obj['/Width']),'height':int(obj['/Height']),
   'bits_per_component':int(obj['/BitsPerComponent']),'packed_pixels_sha256':before,
   'packed_pixels_unchanged':True,'decode_parameters_preserved':True,
   'source_palette':list(raw),'output_palette':mapped})
 final=ContentStream(page.get_contents(),writer)
 geometry_after=[(list(a),o) for a,o in final.operations if o in [b'm',b'l',b'c',b're']]
 assert len(geometry_before)==len(geometry_after)
 max_delta=max((abs(float(x)-float(y)) for (aa,ao),(bb,bo) in zip(geometry_before,geometry_after) for x,y in zip(aa,bb)),default=0)
 assert all(ao==bo and len(aa)==len(bb) for (aa,ao),(bb,bo) in zip(geometry_before,geometry_after))
 assert max_delta<1e-5,max_delta
 with (OUT/(stem+'.pdf')).open('wb') as f:writer.write(f)
 doc=fitz.open(OUT/(stem+'.pdf'))
 doc[0].get_pixmap(matrix=fitz.Matrix(600/72,600/72),alpha=False).save(OUT/(stem+'.png'))
 (OUT/(stem+'.svg')).write_text(doc[0].get_svg_image(text_as_path=False))
 (OUT/(stem+'.preservation.json')).write_text(json.dumps({'source':str(source.relative_to(ROOT)),'unchanged_vector_geometry':True,'path_operations':len(geometry_before),'serialization_max_delta_pt':max_delta,'image_palette':palette},indent=2))
 print(stem,flush=True)
