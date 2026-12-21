"""Exercise actual survey preparation before any Nav2 or Lock2 dispatch."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import pytest
from robot_warehouse.slots import choose_slot

ROOT=Path(__file__).resolve().parents[2]
SURVEY=ROOT/'robot_survey/robot_survey/behaviors.py'
MISSION=ROOT/'robot_task_manager/robot_task_manager/mission.py'


def method():
    n=next(n for n in ast.walk(ast.parse(SURVEY.read_text()))
           if isinstance(n,ast.FunctionDef) and n.name=='prepare_next_survey_target')
    ns={'choose_slot':choose_slot, 'math':math}
    exec(compile(ast.Module(body=[n],type_ignores=[]),str(SURVEY),'exec'),ns)
    return ns[n.name]


class SurveyMock:
    prepare=method()
    def __init__(self, goods, occupied, index):
        self.mission=SimpleNamespace(complete=False, delivered=index)
        self.survey_items=[{'source_id':i,'status':'DELIVERED','label':'hang_a'} for i in range(index)]+[
            {'source_id':index,'label':goods,'status':'PENDING','projection':None}]
        self.survey_current=None; self.slot=None; self.occupied=dict(occupied); self.events=[]
    def clear_storage_path_preview(self): pass
    def emit(self,s): self.events.append(s)
    def fail(self,s): self.events.append(s)
    def storage_drop_pose(self): return (1.,2.,0.)
    def storage_entry_pose(self,drop): return (.6,2.,0.)
    def set_survey_source_status(self,status,allowed):
        # Stop test at projection validation, after actual early selection.
        self.survey_current['status']=status
        self.survey_items[self.mission.delivered]['status']=status
        return True


@pytest.mark.parametrize('goods,occupied,slot,index', [
    ('hang_a',{},'A11',0), ('hang_b',{},'B11',0),
    ('hang_a',{'A11':True},'A21',1), ('hang_b',{'B11':True},'B21',1)])
def test_early_slot_selection_and_retry(goods,occupied,slot,index):
    r=SurveyMock(goods,occupied,index)
    r.prepare(); assert r.slot==slot; assert r.goods is None
    assert r.occupied==occupied
    assert any('stage=SURVEY' in e and 'slot='+slot in e for e in r.events)
    r.prepare(); assert r.slot==slot
    assert sum('PICK_STORAGE_SELECTED' in e for e in r.events)==1


def test_full_type_fails_without_dispatch_or_claiming_slot():
    r=SurveyMock('hang_a',{'A11':True,'A21':True},0); r.prepare()
    assert r.slot is None and r.survey_current is None
    assert r.events==['WAREHOUSE_FULL_FOR_NEXT_SOURCE: P1 goods=hang_a']


def test_lock2_does_not_reselect_destination():
    s=MISSION.read_text()
    assert 'choose_slot(' not in s
    assert 'PICK_STORAGE_CONFIRMED' in s
    assert 'self.occupied[self.slot] = True' in s
