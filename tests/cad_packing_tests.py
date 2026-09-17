"""Verify STL packing preserves exact triangle records and explicit exclusions."""
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
spec=importlib.util.spec_from_file_location('packer',Path(__file__).resolve().parents[1]/'tools/pack-cad-meshes.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def run():
    with tempfile.TemporaryDirectory(prefix='vex-pack-test-') as tmp:
        root=Path(tmp)
        records=[struct.pack('<12fH',*[float(i+j)/100 for j in range(12)],i) for i in range(5)]
        (root/'shape.stl').write_bytes(b'fixture'.ljust(80,b'\0')+struct.pack('<I',5)+b''.join(records))
        manifest={'triangles':5,'components':[{'id':0,'bounds_m':[[0,0,0],[1,1,1]],'triangles':2},
                                              {'id':1,'bounds_m':[[3,3,3],[4,4,4]],'triangles':3}],
                  'visual_meshes':[{'body':'chassis','file':'shape.stl','rgba':[.4,.5,.6,1]}],
                  'optimization':{'components':[{'component':0,'material':0,'output_triangles':2},
                                                 {'component':1,'material':0,'output_triangles':3}]}}
        source=root/'assembly.json';source.write_text(json.dumps(manifest))
        result=m.pack(source,root/'full',3)
        concatenated=b''
        for asset in result['visual_meshes']:
            data=(root/'full'/asset['file']).read_bytes();count=struct.unpack('<I',data[80:84])[0]
            assert count<=3 and len(data)==84+50*count
            assert asset['rgba']==[.4,.5,.6,1]
            concatenated+=data[84:]
        assert concatenated==b''.join(records), 'packing must not alter geometry/normals/attributes'
        filtered=m.pack(source,root/'robot',3,[1])
        assert (root/'robot'/filtered['visual_meshes'][0]['file']).read_bytes()[84:]==b''.join(records[:2])
        assert filtered['triangles']==2 and filtered['bounds_m']==[[0,0,0],[1,1,1]]
        assert len(filtered['excluded_components'])==1
        try:
            m.pack(source,root/'invalid',3,[9]);raise AssertionError('missing component accepted')
        except ValueError as e:assert 'absent' in str(e)
        (root/'shape.stl').write_bytes((root/'shape.stl').read_bytes()[:-1])
        try:
            m.pack(source,root/'truncated',3);raise AssertionError('truncated STL accepted')
        except ValueError as e:assert 'byte/triangle' in str(e)
    print('PASS: lossless native batch split, explicit part exclusions and bounds, source color retention, invalid/truncated inputs')


if __name__=='__main__':run()
