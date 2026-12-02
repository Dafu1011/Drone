import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from .result_report import build_result,format_result,save_result,report_record


class ResultReportTests(unittest.TestCase):
    def record(self,outcome='inconclusive'):
        return dict(schema=1,id='sample',status='complete',reason='returned_home',
                    metrics=dict(targetArea=84843,coveredArea=143,remainingArea=84700,unknownArea=43686,
                                 elapsed=59.562,budget=300,pathLength=11.26),
                    search=dict(task=dict(region='Scene3',id='267'),outcome=outcome,
                                reason='no_feasible_view_or_return_reserve',stoppedAt=55.172,
                                processedFrames=13,failedFrames=0,history=[],detections=[]))

    def test_completed_flight_is_not_a_successful_search(self):
        result=build_result(self.record());text=format_result(result)
        self.assertEqual(result['operation'],'completed');self.assertEqual(result['outcome'],'inconclusive')
        self.assertIn('不能判定区域内无目标',text);self.assertIn('0.169%',text)
        self.assertIn('84,700.00',text);self.assertIn('55.17',text)
        text.encode('gbk')  # Windows cmd must print the result without a Unicode failure.

    def test_all_search_outcomes_are_reported(self):
        for outcome in ('found','cleared_no_detection','inconclusive','searching'):
            data=self.record(outcome)
            if outcome=='found':data['search']['detections']=[dict(pointENU=[1,2,3])]
            result=build_result(data);text=format_result(result)
            self.assertIn('['+outcome+']',text)
            if outcome=='found':self.assertIn('检测目标位置 ENU',text)

    def test_startup_failure_is_unknown_not_zero_percent_clearance(self):
        result=build_result(region='Scene3',task=267,budget=300,error='outside ROI')
        self.assertEqual(result['operation'],'startup_failed');self.assertIsNone(result['coverage'])
        self.assertIn('outside ROI',format_result(result));self.assertIn('未开始 / 未记录',format_result(result))

    def test_landing_failure_does_not_erase_found_but_fails_operation(self):
        result=build_result(self.record('found'),landing_error='retaining hover')
        self.assertEqual(result['outcome'],'found');self.assertEqual(result['operation'],'error')
        self.assertIn('降落状态：未完成',format_result(result))

    def test_reprint_preserves_cleanup_failure_and_user_stop_is_not_runtime_error(self):
        data=self.record('found');data['finalResult']=dict(landingError='retaining hover')
        self.assertEqual(build_result(data)['operation'],'error')
        data=self.record();data['status']='stopped';data['search']['reason']='user_stop'
        result=build_result(data,error='user_stop')
        self.assertEqual(result['operation'],'stopped');self.assertIsNone(result['error'])

    def test_saved_text_json_and_old_landing_record_agree_without_mutating_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);source=root/'sample.json';source.write_text(json.dumps(self.record()),encoding='utf-8')
            raw=source.read_bytes();folder=root/'coverage_runs/cli-live/sample';folder.mkdir(parents=True)
            landing=dict(groundContact=True,disarmed=True,apiControl=False)
            (folder/'replay.json').write_text(json.dumps(dict(id='sample',landing=landing)),encoding='utf-8')
            with contextlib.redirect_stdout(io.StringIO()):r=report_record(source,root)
            self.assertEqual(r['landing'],landing);self.assertEqual(source.read_bytes(),raw)
            self.assertEqual(json.loads((root/'sample-result.json').read_text(encoding='utf-8'))['coverage'],143/84843)
            self.assertIn('已接地、停桨', (root/'sample-result.txt').read_text(encoding='utf-8'))

    def test_cli_prints_and_saves_startup_error(self):
        from .search_cli import main
        with tempfile.TemporaryDirectory() as tmp,patch('sys.argv',['search_main.py','--output',tmp]),\
             patch('coverage_mission.search_cli.Config.validate',side_effect=ValueError('preflight fixture failed')):
            output=io.StringIO()
            with contextlib.redirect_stdout(output),self.assertRaises(SystemExit) as exit_context:main()
            self.assertEqual(exit_context.exception.code,1)
            self.assertIn('最终搜索结果',output.getvalue());self.assertIn('启动失败',output.getvalue())
            self.assertEqual(len(list(Path(tmp).glob('*-result.json'))),1)

    def test_cli_found_saves_a_final_result_without_replacing_real_live_feed(self):
        from .search_cli import main
        class Detector:
            negative_validated=False
            def detect(self,frame,timeout):
                return dict(valid=True,present=True,score=.99,pointENU=[25,50,0])
        with tempfile.TemporaryDirectory() as tmp,patch('sys.argv',['search_main.py','--mode','synthetic','--output',tmp]),\
             patch('coverage_mission.search_cli.IdealSyntheticDetector',return_value=Detector()),\
             patch('coverage_mission.search_cli.LivePublisher'):
            output=io.StringIO()
            with contextlib.redirect_stdout(output):main()
            self.assertIn('[found]',output.getvalue());self.assertIn('最终搜索结果',output.getvalue())
            path=next(Path(tmp).glob('*-result.json'));result=json.loads(path.read_text(encoding='utf-8'))
            record=json.loads(Path(result['record']).read_text(encoding='utf-8'))
            self.assertEqual(record['finalResult']['outcome'],'found')
            self.assertEqual(result['operation'],'completed')


if __name__=='__main__':unittest.main()
