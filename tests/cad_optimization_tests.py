import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import numpy as np
spec=importlib.util.spec_from_file_location('optimizer',Path(__file__).resolve().parents[1]/'tools/optimize-cad.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def cube():
    vertices=[];faces=[]
    n=12
    for axis in range(3):
        a,b=(axis+1)%3,(axis+2)%3
        for side in (0,1):
            offset=len(vertices)
            for i in range(n+1):
                for j in range(n+1):
                    point=[0.,0.,0.];point[axis]=side*.02;point[a]=i/n*.02;point[b]=j/n*.02
                    vertices.append(point)
            for i in range(n):
                for j in range(n):
                    p=offset+i*(n+1)+j;q=p+n+1
                    pair=[(p,q,q+1),(p,q+1,p+1)]
                    faces.extend(pair if side else [(a,c,b) for a,b,c in pair])
    return np.array(vertices),np.array(faces,dtype=np.int32)


def run():
    vertices,faces=cube()
    v,f,stats=m.optimize(vertices,faces,.05,12,.0001)
    assert len(f)<len(faces)*.1
    assert np.max(np.abs(v.min(axis=0)-vertices.min(axis=0)))<1e-8
    assert np.max(np.abs(v.max(axis=0)-vertices.max(axis=0)))<1e-8
    combined_v=np.concatenate([vertices,vertices*.1+.05])
    combined_f=np.concatenate([faces,faces+len(vertices)])
    island_v,island_f,island_stats=m.optimize(combined_v,combined_f,.02,24,.0001)
    assert island_stats['connected_pieces']==2, 'fused CAD part retains both disconnected solids'
    assert len(island_f)<len(combined_f)*.2
    assert np.any(island_v[:,0]>.05) and np.any(island_v[:,0]<.02), 'tiny solid must remain'
    with tempfile.TemporaryDirectory(prefix='vex-lod-test-') as tmp:
        root=Path(tmp);raw=root/'raw';raw.mkdir()
        with (raw/'material-00.obj').open('w') as stream:
            for component in (0,1):
                stream.write(f'g component_{component}\n')
                for point in vertices:stream.write('v '+' '.join(map(str,point))+'\n')
                offset=component*len(vertices)+1
                for triangle in faces:stream.write('f '+' '.join(str(int(i)+offset) for i in triangle)+'\n')
        manifest={'source_sha256':'a'*64,'triangles':2*len(faces),
                  'components':[{'id':i,'triangles':len(faces),'bounds_m':None} for i in (0,1)],
                  'visual_meshes':[{'file':'material-00.obj','rgba':[1,0,0,1],'triangles':2*len(faces)}]}
        path=root/'assembly.json';path.write_text(json.dumps(manifest))
        result=m.convert(raw,path,root/'optimized',.05,12,.1)
        assert len(result['components'])==2
        assert len(result['optimization']['components'])==2, 'overlapping parts simplified separately'
        stl=root/'optimized/material-00.stl';data=stl.read_bytes();count=struct.unpack('<I',data[80:84])[0]
        assert count==result['triangles'] and len(data)==84+50*count
        assert result['source_triangles']==2*len(faces)
        manifest['components'][0]['triangles']+=1;path.write_text(json.dumps(manifest))
        try:
            m.convert(raw,path,root/'mismatch',.05,12,.1)
            raise AssertionError('mismatched inventory accepted')
        except ValueError as e:assert 'count mismatch' in str(e)
    print('PASS: dense cube retains extent, overlapping parts remain separate, STL counts valid, mismatched inventory rejected')


if __name__=='__main__':run()
