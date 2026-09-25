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
        # Inventory, colours, bounds and transforms have to survive the split. The
        # packer rewrites which file a triangle lives in and nothing else; if it also
        # moved a component or dropped a colour, every downstream placement would be
        # wrong in a way that only shows up as a render that looks subtly off.
        before = json.loads(source.read_text())
        after = split
        assert [c['id'] for c in before['components']] == [c['id'] for c in after['components']], \
            'the component inventory is unchanged by packing'
        assert [c['bounds_m'] for c in before['components']] == [c['bounds_m'] for c in after['components']], \
            'component bounds are unchanged by packing'
        assert all(before['components'][i].get('transform_mm') == after['components'][i].get('transform_mm')
                   for i in range(len(before['components']))), 'component transforms are unchanged by packing'
        assert {tuple(a['rgba']) for a in after['visual_meshes']} == \
               {tuple(m['rgba']) for m in before['visual_meshes']}, 'source colours are carried through'
        assert after['triangles'] == before['triangles'], 'no triangle is gained or lost'
        assert after['packing']['body_manifest'] == 'bodies.json', 'the manifest used is recorded'

        # An imported robot's manifest names its own bodies, so the fixed 1516X list
        # must not apply to it; and a manifest still carrying assignments in doubt is
        # refused, because meshes packed against a doubtful split are the expensive
        # thing to redo.
        imported={'schema_version':1,'mapper':'vexsim map-bodies.py v1','review':[],
                  'bodies':[{'name':'chassis','components':[0]},{'name':'turret','components':[1]}]}
        (root/'imported.json').write_text(json.dumps(imported))
        arbitrary=m.pack(source,root/'imported',3,(),root/'imported.json')
        assert {a['body'] for a in arbitrary['visual_meshes']}=={'chassis','turret'}, \
            'an imported manifest names its own bodies'
        turret=b''.join((root/'imported'/a['file']).read_bytes()[84:]
                        for a in arbitrary['visual_meshes'] if a['body']=='turret')
        assert turret==b''.join(records[2:]), 'an arbitrary body keeps its own triangles unchanged'
        imported['review']=[{'id':1,'name':'Screw','body':'turret','why':'crosses the boundary'}]
        (root/'doubt.json').write_text(json.dumps(imported))
        try:
            m.pack(source,root/'doubt',3,(),root/'doubt.json');raise AssertionError('manifest in doubt accepted')
        except ValueError as e:assert 'marked for review' in str(e)
        (root/'shape.stl').write_bytes((root/'shape.stl').read_bytes()[:-1])
        try:
            m.pack(source,root/'truncated',3);raise AssertionError('truncated STL accepted')
        except ValueError as e:assert 'byte/triangle' in str(e)
    print('PASS: lossless native batch split, explicit part exclusions and bounds, per-body splitting and '
          'manifest refusals, source color retention, invalid/truncated inputs')


if __name__=='__main__':run()
