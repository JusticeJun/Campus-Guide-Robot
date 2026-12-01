import json

import pytest
from test_mission import config, catalog
from campus_mission.semantic_discovery import queue, persist, report, apply_relevance_policy
from campus_mission.semantic_ingest import ImageLabels
from campus_mission.semantic import Feature, Evidence, ObservationPlanner
from campus_mission.offline_lock import discovery_lock, ensure_no_discovery


def frames(store):
    with store.connect() as db:
        for n in range(1,21):
            db.execute('INSERT INTO frames(node_id,pose,image_sha256,label_state) VALUES(?,?,?,?)',
                       (n,json.dumps({'x':n*5,'y':0,'yaw':0}) if n!=20 else 'null','a'*64,'proposed'))


def test_discovery_revisits_coarse_labels_and_spreads_full_recording(config):
    s=catalog(config).semantic;frames(s)
    selected=queue(s,'test',['facilities','signs'],20)
    assert len(selected)==20 and any(n==20 for n,p in selected)
    assert max(n for n,p in selected[:4])-min(n for n,p in selected[:4])>=10
    empty=ImageLabels(objects=[],limitations='No visible facilities')
    node=selected[0][0]
    persist(s,node,'test','facilities',empty,'a'*64)
    assert dict(queue(s,'test',['facilities','signs'],20))[node]==['signs']
    assert node in dict(queue(s,'new_model',['facilities'],20))


def test_new_categories_are_preserved_without_invented_metric_geometry(config):
    c=catalog(config);frames(c.semantic)
    labels=ImageLabels(objects=[{'kind':'vending_machine','box':[100,100,200,400],
                                'description':'Drink vending machine','readable_text':''},
                               {'kind':'parcel_locker','box':[400,100,500,400],
                                'description':'Possible lockers','readable_text':''}],limitations='Candidate only')
    assert persist(c.semantic,1,'test','facilities',labels,'a'*64)==2
    assert persist(c.semantic,1,'test','facilities',labels,'a'*64)==0
    result=report(c.semantic,'parcel_locker')
    assert result['total']==2 and result['matching']==1
    assert result['observations'][0]['geometry'] is None
    assert c.semantic.features()==[]
    c.semantic.save(Feature(id='sem_locker',name='택배 보관함',kind='parcel_locker'))
    with pytest.raises(ValueError,match='검증'):ObservationPlanner(c).plan('sem_locker')


def test_discovery_rejects_wrong_source_and_rolls_back_invalid_boxes(config):
    s=catalog(config).semantic;frames(s)
    empty=ImageLabels(objects=[],limitations='')
    with pytest.raises(ValueError,match='해시'):persist(s,1,'test','signs',empty,'b'*64)
    labels=ImageLabels(objects=[{'kind':'bin','box':[500,100,100,300],'description':'bin','readable_text':''}],limitations='')
    with pytest.raises(ValueError,match='상자'):persist(s,1,'test','signs',labels,'a'*64)
    assert report(s)['completed_passes']==0


def test_offline_interlock_releases_on_failure(tmp_path,monkeypatch):
    import campus_mission.offline_lock as mod
    monkeypatch.setattr(mod,'lock_path',lambda:tmp_path/'discovery.lock')
    with pytest.raises(RuntimeError):
        with discovery_lock():
            assert mod.offline_gpu_busy()
            with pytest.raises(ValueError,match='오프라인 작업'):ensure_no_discovery()
            raise RuntimeError('interrupted')
    ensure_no_discovery()
    assert not mod.offline_gpu_busy()


def test_incidental_objects_and_unknown_categories_do_not_enter_mission_knowledge(config):
    s=catalog(config).semantic;frames(s)
    kinds=['manhole','bicycle','vending_machine','entrance','parcel_locker','unclassified_fixture']
    labels=ImageLabels(objects=[{'kind':k,'box':[10,10,100,100],'description':k,'readable_text':''}
                               for k in kinds],limitations='')
    assert persist(s,1,'test','facilities',labels,'a'*64)==3
    assert set(report(s)['counts'])=={'vending_machine','entrance','parcel_locker'}
    assert report(s)['excluded_observations']=={'irrelevant':2,'relevance_pending':1}
    with s.connect() as db:
        # Simulate legacy visually reviewed detections; source evidence survives cleanup.
        db.execute("UPDATE observations SET state='reviewed_visual' WHERE kind='manhole'")
    assert apply_relevance_policy(s)==1
    assert apply_relevance_policy(s)==0
    with s.connect() as db:
        state,raw=db.execute("SELECT state,body FROM observations WHERE kind='manhole'").fetchone()
        assert state=='irrelevant' and json.loads(raw)['previous_review_state']=='reviewed_visual'
        assert db.execute('SELECT count(*) FROM observations').fetchone()[0]==len(kinds)
    with pytest.raises(ValueError,match='임무 대상'):
        s.save(Feature(id='sem_manhole',name='맨홀 덮개',kind='manhole'))


def test_display_fragments_are_not_targets_but_named_places_are(config):
    c=catalog(config);s=c.semantic
    for identifier,name in [('fragment','화단 19'),('named','중앙 정원')]:
        s.save(Feature(id='sem_'+identifier,name=name,kind='planter',
                       evidence=[Evidence(source='display.yaml',method='display_prior')]))
    assert [t.id for t in s.targets()]==['sem_named']
    assert s.resolve('화단 19 확인')['status']=='clarify'
    with pytest.raises(ValueError,match='의미 대상'):
        ObservationPlanner(c).plan('sem_fragment')
