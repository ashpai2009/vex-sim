"""Verify STL packing preserves exact triangle records, exclusions and body splits."""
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
        # A body manifest splits the same records per body without altering them.
        bodies={'schema_version':1,'checks':[{'name':'wheel_count','passed':True}],
                'bodies':[{'name':'chassis','components':[0]},{'name':'wheel0','components':[1]}]}
        (root/'bodies.json').write_text(json.dumps(bodies))
        split=m.pack(source,root/'split',3,(),root/'bodies.json')
        per_body={}
        for asset in split['visual_meshes']:
            per_body.setdefault(asset['body'],b'')
            per_body[asset['body']]+=(root/'split'/asset['file']).read_bytes()[84:]
            assert asset['file'].startswith(asset['body']+'-'), 'split files name their body'
        assert per_body['chassis']==b''.join(records[:2]), 'chassis keeps its own triangles unchanged'
        assert per_body['wheel0']==b''.join(records[2:]), 'wheel keeps its own triangles unchanged'
        assert split['triangles']==5, 'body split is lossless'
        bodies['bodies'][1]['components']=[]
        (root/'gap.json').write_text(json.dumps(bodies))
        try:
            m.pack(source,root/'gap',3,(),root/'gap.json');raise AssertionError('unmapped component accepted')
        except ValueError as e:assert 'not mapped to any body' in str(e)
        bodies['bodies'][1]['components']=[0]
        (root/'overlap.json').write_text(json.dumps(bodies))
        try:
            m.pack(source,root/'overlap',3,(),root/'overlap.json');raise AssertionError('duplicate component accepted')
        except ValueError as e:assert 'two bodies' in str(e)
        bodies['bodies'][1]['components']=[1]
        bodies['checks']=[{'name':'axles_horizontal','passed':False}]
        (root/'failed.json').write_text(json.dumps(bodies))
        try:
            m.pack(source,root/'failed',3,(),root/'failed.json');raise AssertionError('failing manifest accepted')
        except ValueError as e:assert 'failing checks' in str(e)
        (root/'shape.stl').write_bytes((root/'shape.stl').read_bytes()[:-1])
        try:
            m.pack(source,root/'truncated',3);raise AssertionError('truncated STL accepted')
        except ValueError as e:assert 'byte/triangle' in str(e)
    print('PASS: lossless native batch split, explicit part exclusions and bounds, per-body splitting and '
          'manifest refusals, source color retention, invalid/truncated inputs')


if __name__=='__main__':run()
