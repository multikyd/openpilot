import unittest
from queue import Queue
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from openpilot.selfdrive.ui.onroad import brake_vehicle_model as model


class FakeQueue(Queue):
  def close(self):
    pass

  def cancel_join_thread(self):
    pass


class FakeProcess:
  def is_alive(self):
    return True

  def terminate(self):
    pass

  def join(self, timeout=None):
    pass


class VehicleModelTest(unittest.TestCase):
  def test_small_model_preserves_distant_lead_detail_and_clamps_to_camera(self):
    roi = (628, 372, 44, 39)
    self.assertEqual(model.vehicle_crop(1344, 760, roi, 160), (562, 303, 176, 176))
    self.assertEqual(model.vehicle_crop(1344, 760, (1300, 721, 44, 39), 160), (1168, 584, 176, 176))
    self.assertEqual(model.vehicle_crop(1344, 760, (0, 0, 200, 170), 160), (0, 0, 470, 374))
    for size in (320, 640):
      self.assertEqual(model.vehicle_crop(1344, 760, roi, size), (0, 0, 1344, 760))

  def helper(self):
    with patch.dict('os.environ', {'LEAD_BRAKE_MODEL': '0'}):
      helper = model.BrakeVehicleModel()
    helper.enabled = helper.ready = True
    helper.process = FakeProcess()
    helper.inbox, helper.outbox = FakeQueue(1), FakeQueue(2)
    helper.last_submit = 100.
    return helper

  def test_on_off_display_hints_do_not_override_fast_release_or_onset(self):
    on, off = dict(state='ON'), dict(state='OFF')
    self.assertEqual(model.fuse_observation(model.Observation(), on).state, 'ON')
    self.assertEqual(model.fuse_observation(model.Observation(), off).state, 'OFF')
    self.assertEqual(model.fuse_observation(model.Observation('ON'), off).state, 'ON')
    self.assertEqual(model.fuse_observation(model.Observation('OFF'), on).state, 'UNKNOWN')
    self.assertEqual(model.fuse_observation(model.Observation('UNKNOWN','RELEASE_PENDING'), on).state, 'UNKNOWN')

  def test_model_state_is_more_short_lived_than_outline(self):
    h = self.helper()
    h.result = (0,100.,(100,100,100,100),dict(box=(110,110,80,80),state='ON',confidence=.9))
    self.assertEqual(h.current_state((100,100,100,100),0,100.5)['state'],'ON')
    self.assertIsNone(h.current_state((100,100,100,100),0,101.6))
    self.assertIsNotNone(h.current_box((100,100,100,100),0,101.6))
    h.result[-1]['confidence'] = .7
    self.assertIsNone(h.current_state((100,100,100,100),0,100.5))

  def test_decode_scale_and_class_agnostic_nms(self):
    raw = np.zeros((1,6,8400), np.float32)
    raw[0,:,0] = (150,200,100,80,.1,.9)
    raw[0,:,1] = (151,200,100,80,.85,.1)
    found = model.decode_predictions(raw,1280,640)
    self.assertEqual(len(found),1)
    np.testing.assert_allclose(found[0]['box'], (200,160,200,80))
    self.assertEqual(found[0]['state'],'ON')

  def test_malformed_and_nonfinite_model_output(self):
    with self.assertRaises(ValueError):
      model.decode_predictions(np.zeros((1,7,8400)),640,640)
    raw = np.zeros((1,6,8400),np.float32)
    raw[0,:,0] = (np.nan,200,100,80,.1,.99)
    self.assertEqual(model.decode_predictions(raw,640,640),[])

  def test_sign_and_neighbour_do_not_replace_projected_lead(self):
    car = dict(box=(110,110,90,100),confidence=.8,state='ON')
    sign = dict(box=(420,50,140,200),confidence=.99,state='ON')
    self.assertIs(model.select_lead_box([sign,car],(100,100,110,120)),car)
    self.assertIsNone(model.select_lead_box([sign],(100,100,110,120)))

  def test_ambiguous_overlapping_vehicles_hide_outline(self):
    a = dict(box=(100,100,100,100),confidence=.8,state='ON')
    b = dict(box=(105,100,100,100),confidence=.8,state='OFF')
    self.assertIsNone(model.select_lead_box([a,b],(100,100,100,100)))

  def test_current_box_follows_small_projection_motion_and_expires(self):
    h = self.helper()
    h.result = (2,100.,(100,100,100,100),dict(box=(110,110,80,80),state='ON',confidence=.9))
    np.testing.assert_allclose(h.current_box((105,105,100,100),2,100.5),(115,115,80,80))
    self.assertIsNone(h.current_box((105,105,100,100),3,100.5))
    self.assertIsNone(h.current_box((105,105,100,100),2,102.01))
    self.assertIsNone(h.current_box((200,100,100,100),2,100.5))
    h.clear()
    self.assertIsNone(h.result)

  def test_smooth_approach_tracks_only_the_outline_with_bounded_scale(self):
    h = self.helper()
    h.result = (2, 100., (100, 100, 100, 100), dict(box=(110,110,80,80), state='ON', confidence=.95))
    for i in range(6):
      roi = (100-5*i, 100-5*i, 100+10*i, 100+10*i)
      np.testing.assert_allclose(h.current_box(roi, 2, 100.+i*.1), (110-4*i, 110-4*i, 80+8*i, 80+8*i))
    self.assertIsNone(h.current_state(roi, 2, 100.5))
    self.assertFalse(model.lamp_projection_valid(h.result[2], roi))
    self.assertIsNone(h.current_box((70, 70, 160, 160), 2, 100.6))
    self.assertIsNone(h.current_box((100, 100, 100, 100), 2, 100.7))

  def test_far_edge_jump_invalidates_outline_even_if_projection_returns(self):
    h = self.helper()
    roi = (100, 100, 100, 100)
    h.result = (2, 100., roi, dict(box=(110,110,80,80), state='ON', confidence=.95))
    self.assertIsNone(h.current_box((100, 100, 135, 100), 2, 100.5))
    self.assertIsNone(h.current_box(roi, 2, 100.6))
    self.assertIsNone(h.current_state(roi, 2, 100.6))

  def test_outline_bridges_slow_inference_but_brake_state_still_expires(self):
    h = self.helper()
    h.interval = 3.25
    h.result = (2, 100., (100,100,100,100), dict(box=(110,110,80,80),state='ON',confidence=.95))
    np.testing.assert_allclose(h.current_box((105,105,110,110),2,103.9), (116,116,88,88))
    self.assertIsNone(h.current_state((105,105,110,110),2,103.9))
    self.assertIsNone(h.current_box((105,105,110,110),2,104.26))

  def test_outline_has_hard_age_bound_and_does_not_refresh_its_anchor(self):
    h = self.helper()
    h.interval = 30.
    h.result = (2, 100., (100,100,100,100), dict(box=(110,110,80,80),state='ON',confidence=.95))
    for t in (102.1, 103., 104., 105., 106.):
      self.assertIsNotNone(h.current_box((100,100,100,100),2,t))
    self.assertEqual(h.result[1],100.)
    self.assertIsNone(h.current_box((100,100,100,100),2,106.01))
    self.assertIsNone(h.current_box((100,100,100,100),2,99.99))

  def test_extended_outline_still_clears_on_target_change_and_projection_jump(self):
    h = self.helper()
    h.interval = 3.25
    h.result = (2, 100., (100,100,100,100), dict(box=(110,110,80,80),state='ON',confidence=.95))
    self.assertIsNone(h.current_box((100,100,100,100),3,103.))
    self.assertIsNone(h.current_box((130,100,100,100),2,103.))
    self.assertIsNone(h.current_box((100,100,150,150),2,103.))
    h.clear()
    self.assertIsNone(h.current_box((100,100,100,100),2,103.))

  def test_new_model_miss_removes_extended_outline_immediately(self):
    h = self.helper()
    h.interval = 3.25
    h.last_submit = 100.
    h.result = (2, 99., (0,0,80,60), dict(box=(0,0,80,60),state='ON',confidence=.95))
    self.assertIsNotNone(h.current_box((0,0,80,60),2,102.5))
    h.outbox.put(('result',2,102.1,(0,0,80,60),None,.65))
    self.assertIsNone(h.tick(NS(),(0,0,80,60),2,102.8))
    self.assertIsNone(h.current_box((0,0,80,60),2,102.8))

  def test_projected_outline_frames_do_not_copy_images_or_schedule_inference(self):
    h = self.helper()
    h.interval = 3.25
    h.last_submit = 100.
    h.result = (2, 99.4, (0,0,80,60), dict(box=(0,0,80,60),state='ON',confidence=.95))
    with patch.object(model,'copy_nv12_roi') as copied:
      for t in np.arange(102.,103.2,.02):
        self.assertIsNotNone(h.tick(NS(),(0,0,80,60),2,float(t)))
      copied.assert_not_called()
    self.assertTrue(h.inbox.empty())
    self.assertEqual(h.interval,3.25)
    self.assertEqual(h.last_submit,100.)

  def test_stale_generation_does_not_adopt_model_result(self):
    h = self.helper()
    h.busy = True
    h.outbox.put(('result',1,99.9,(0,0,80,60),dict(box=(0,0,80,60),confidence=.8,state='ON'),.1))
    frame = NS(width=80,height=60)
    self.assertIsNone(h.tick(frame,(0,0,80,60),2,100.))
    self.assertIsNone(h.result)

  def test_slow_inference_waits_before_bounded_retry(self):
    h = self.helper()
    h.outbox.put(('result',0,99.9,(0,0,80,60),None,1.1))
    self.assertIsNone(h.tick(NS(),(0,0,80,60),0,100.))
    self.assertTrue(h.enabled)
    self.assertEqual(h.status,'retry_wait:inference_too_slow')
    self.assertEqual(h.retry_at,130.)
    self.assertEqual(h.report['elapsed_ms'],1100.)

  def test_one_pending_frame_and_adaptive_duty_cycle(self):
    h = self.helper()
    h.busy = True
    h.submitted = 100.
    h.last_submit = 90.
    with patch.object(model,'copy_nv12_roi') as copied:
      h.tick(NS(),(0,0,80,60),0,100.)
      copied.assert_not_called()
    h.outbox.put(('result',0,100.,(0,0,80,60),None,.4))
    h.last_submit = 100.
    h.tick(NS(),(0,0,80,60),0,100.5)
    self.assertEqual(h.interval,2.)
    self.assertFalse(h.busy)

  def test_sustained_low_ui_fps_disables_optional_worker(self):
    h = self.helper()
    h.tick(NS(),(0,0,80,60),0,100.,fps=25)
    self.assertTrue(h.enabled)
    self.assertIsNone(h.tick(NS(),(0,0,80,60),0,103.1,fps=25))
    self.assertFalse(h.enabled)
    self.assertEqual(h.status,'ui_fps_low')

  def test_gray_nv12_input_has_correct_scale_shape_and_no_shared_view(self):
    raw = np.full(80*60*3//2,128,np.uint8)
    frame = NS(data=raw,stride=80,uv_offset=80*60)
    tensor = model.nv12_input(frame,80,60)
    self.assertEqual(tensor.shape,(1,3,640,640))
    self.assertEqual(tensor.dtype,np.float32)
    np.testing.assert_allclose(tensor,128/255,atol=1e-6)
    raw[:]=0
    np.testing.assert_allclose(tensor,128/255,atol=1e-6)

  def test_launcher_drops_realtime_policy_before_queue_feeder_and_spawn(self):
    calls=[]
    class Process(FakeProcess):
      def start(self):
        calls.append('spawn')
    class Context:
      def Queue(self, maxsize):
        calls.append('queue')
        return FakeQueue(maxsize)
      def Process(self, **kwargs):
        return Process()
    h = self.helper()
    h.process = None
    h.launching = True
    with patch.object(model,'_background_priority',side_effect=lambda:calls.append('priority')), patch.object(model.mp,'get_context',return_value=Context()):
      h._launch()
    self.assertEqual(calls,['priority','queue','queue','spawn'])
    h.close()

  def test_warmup_has_no_live_frame_submission_and_its_own_timeout(self):
    h=self.helper();h.ready=False;h.started=80.;h.phase='warmup'
    with patch.object(model,'copy_nv12_roi') as copy:
      h.tick(NS(),(0,0,80,60),0,110.)
      self.assertTrue(h.enabled)
      self.assertEqual(h.retry_count,0)
      copy.assert_not_called()
      h.tick(NS(),(0,0,80,60),0,141.)
    self.assertEqual(h.status,'retry_wait:warmup_timeout')

  def test_live_timeout_is_distinct_from_process_exit(self):
    h=self.helper();h.busy=True;h.submitted=100.
    h.tick(NS(),(0,0,80,60),0,102.1)
    self.assertEqual(h.status,'retry_wait:inference_timeout')
    self.assertIsNone(h.report['exit_code'])
    class Dead(FakeProcess):
      exitcode=-9
      pid=123
      def is_alive(self):return False
    h=self.helper();h.process=Dead()
    h.tick(NS(),(0,0,80,60),0,100.)
    self.assertEqual(h.status,'retry_wait:worker_exit')
    self.assertEqual(h.report['exit_code'],-9)
    self.assertEqual(h.report['worker_pid'],123)

  def test_retry_budget_and_no_work_during_cooldown(self):
    h=self.helper()
    h._fail('inference_timeout',100.)
    with patch.object(model,'Thread') as thread:
      h.tick(NS(),(0,0,80,60),0,120.)
      thread.assert_not_called()
    self.assertEqual(h.retry_at,130.)
    h._fail('inference_timeout',140.)
    self.assertEqual(h.retry_at,200.)
    h._fail('inference_timeout',210.)
    self.assertFalse(h.enabled)
    self.assertEqual(h.status,'disabled:inference_timeout')

  def test_late_result_is_not_shown_after_warmup(self):
    h=self.helper()
    h.outbox.put(('result',0,98.,(0,0,80,60),dict(box=(0,0,80,60),confidence=.9,state='ON'),.4))
    self.assertIsNone(h.tick(NS(),(0,0,80,60),0,100.))
    self.assertIsNone(h.result)

  def test_worker_warms_with_dummy_input_before_ready(self):
    calls=[]
    class Session:
      def get_inputs(self):return [NS(name='images',shape=[1,3,640,640])]
      def get_outputs(self):return [NS(shape=[1,6,8400])]
      def run(self,outputs,inputs):
        calls.append(inputs['images'].shape)
        return [np.zeros((1,6,8400),np.float32)]
    ort=NS(SessionOptions=lambda:NS(add_session_config_entry=lambda *a:None),ExecutionMode=NS(ORT_SEQUENTIAL=0),InferenceSession=lambda *a,**k:Session())
    inbox,outbox=Queue(),Queue();inbox.put(None)
    with patch.dict('sys.modules',{'onnxruntime':ort}),patch.object(model,'_background_priority'),patch.object(model,'use_runtime'):
      model._worker(inbox,outbox,'dummy')
    self.assertEqual(outbox.get()[0:2],('phase','warmup'))
    self.assertEqual(outbox.get()[0],'ready')
    self.assertEqual(calls,[(1,3,640,640),(1,3,640,640)])

  def test_priority_is_not_lowered_twice_in_child(self):
    calls=[]
    with patch.object(model.os,'sched_setscheduler',create=True),patch.object(model.os,'sched_setaffinity',create=True),patch.object(model.os,'sched_param',create=True),patch.object(model.os,'SCHED_OTHER',0,create=True),patch.object(model.os,'nice',side_effect=lambda n:10 if n==0 else calls.append(n),create=True):
      model._background_priority()
    self.assertEqual(calls,[])

  def test_320_grid_decodes_back_to_original_camera_coordinates(self):
    raw=np.zeros((1,6,2100),np.float32)
    raw[0,:,0]=(75,100,50,40,.1,.95)
    found=model.decode_predictions(raw,1280,640,input_size=320)
    np.testing.assert_allclose(found[0]['box'],(200,160,200,80))
    self.assertEqual(found[0]['state'],'ON')
    with self.assertRaises(ValueError):model.decode_predictions(raw,1280,640,input_size=640)

  def test_320_nv12_input_keeps_full_frame_and_expected_shape(self):
    raw=np.full(80*60*3//2,128,np.uint8)
    frame=NS(data=raw,stride=80,uv_offset=80*60)
    tensor=model.nv12_input(frame,80,60,input_size=320)
    self.assertEqual(tensor.shape,(1,3,320,320))
    np.testing.assert_allclose(tensor,128/255,atol=1e-6)

  def test_lightweight_hint_uses_stricter_threshold_without_hiding_vehicle(self):
    h=self.helper();h.input_size=320
    h.result=(0,100.,(100,100,100,100),dict(box=(110,110,80,80),state='ON',confidence=.85))
    self.assertIsNotNone(h.current_box((100,100,100,100),0,100.1))
    self.assertIsNone(h.current_state((100,100,100,100),0,100.1))
    h.result[-1]['confidence']=.95
    self.assertEqual(h.current_state((100,100,100,100),0,100.1)['state'],'ON')

  def test_legacy_variant_remains_selectable(self):
    with patch.dict('os.environ',{'LEAD_BRAKE_VARIANT':'legacy'}):
      h=model.BrakeVehicleModel()
    self.assertEqual(h.model_path,model.LEGACY_MODEL)
    self.assertEqual(h.input_size,640)

  def test_device_warmup_selects_faster_candidate_and_survives_int8_error(self):
    for int8_latency in (.005,.03,None):
      clock=[100.]
      class Session:
        def __init__(self,path):self.quant='int8' in path
        def get_inputs(self):return [NS(name='images',shape=[1,3,320,320])]
        def get_outputs(self):return [NS(shape=[1,6,2100])]
        def run(self,outputs,inputs):
          if self.quant and int8_latency is None:raise RuntimeError('unsupported quant operator')
          clock[0] += int8_latency if self.quant else .02
      ort=NS(SessionOptions=lambda:NS(add_session_config_entry=lambda *a:None),ExecutionMode=NS(ORT_SEQUENTIAL=0),InferenceSession=lambda path,*a,**k:Session(path))
      inbox,outbox=Queue(),Queue();inbox.put(None)
      with patch.dict('os.environ',{'LEAD_BRAKE_VARIANT':'auto'}),patch.dict('sys.modules',{'onnxruntime':ort}),patch.object(model,'_background_priority'),patch.object(model,'use_runtime'),patch.object(model.Path,'is_file',return_value=True),patch.object(model.time,'monotonic',side_effect=lambda:clock[0]),patch.object(model.time,'process_time',side_effect=lambda:clock[0]):
        model._worker(inbox,outbox,str(model.LIGHT_MODEL))
      messages=[]
      while not outbox.empty():messages.append(outbox.get())
      ready=next(m for m in messages if m[0]=='ready')
      self.assertEqual(ready[2]['input_size'],320)
      self.assertEqual(ready[2]['model'],model.QUANT_MODEL.name if int8_latency==.005 else model.LIGHT_MODEL.name)
      self.assertEqual(len(ready[2]['benchmarks']),2)

  def test_total_cpu_time_limits_parallel_inference_duty(self):
    h=self.helper()
    h.outbox.put(('result',0,100.,(0,0,80,60),None,.4,dict(cpu_ms=800.)))
    h.tick(NS(),(0,0,80,60),0,100.5)
    self.assertEqual(h.interval,4.)
    self.assertEqual(model.fuse_observation(model.Observation('UNKNOWN','CENTER_LAMP_RELEASE'),dict(state='ON')).state,'UNKNOWN')

  def test_slow_single_thread_benchmarks_two_without_spinning(self):
    clock=[100.];configs=[]
    class Session:
      def __init__(self, options):self.threads=options.intra_op_num_threads
      def get_inputs(self):return [NS(name='images',shape=[1,3,320,320])]
      def get_outputs(self):return [NS(shape=[1,6,2100])]
      def run(self,outputs,inputs):clock[0] += 1.4 if self.threads==1 else .75
    def options():
      entries={};configs.append(entries)
      return NS(add_session_config_entry=lambda k,v:entries.update({k:v}))
    ort=NS(SessionOptions=options,ExecutionMode=NS(ORT_SEQUENTIAL=0),InferenceSession=lambda path,opts,**kw:Session(opts))
    inbox,outbox=Queue(),Queue();inbox.put(None)
    with patch.dict('sys.modules',{'onnxruntime':ort}),patch.object(model,'_background_priority'),patch.object(model,'use_runtime'),patch.object(model.os,'cpu_count',return_value=4),patch.object(model.time,'monotonic',side_effect=lambda:clock[0]),patch.object(model.time,'process_time',side_effect=lambda:clock[0]):
      model._worker(inbox,outbox,'dummy')
    messages=[]
    while not outbox.empty():messages.append(outbox.get())
    ready=next(m for m in messages if m[0]=='ready')
    self.assertEqual(ready[2]['threads'],2)
    self.assertEqual([b['threads'] for b in ready[2]['benchmarks']],[1,2])
    for entries in configs:
      self.assertEqual(entries['session.intra_op.allow_spinning'],'0')
      self.assertEqual(entries['session.inter_op.allow_spinning'],'0')

  def test_small_fallback_never_supplies_brake_state(self):
    h=self.helper();h.input_size=160
    self.assertIsNone(h.current_state((0,0,80,60),0,100.))

  def test_small_decode_and_crop_tensor_shape(self):
    raw=np.zeros((1,6,525),np.float32)
    self.assertEqual(model.decode_predictions(raw,100,100,input_size=160),[])

  def test_ready_metadata_and_live_cpu_diagnostics_are_preserved(self):
    h=self.helper();h.ready=False;h.started=99.
    h.outbox.put(('ready',.1,dict(input_size=320,model='light',benchmarks=[])))
    h.tick(NS(),(0,0,80,60),0,100.)
    self.assertEqual(h.input_size,320)
    self.assertEqual(h.report['model'],'light')
    h.outbox.put(('result',0,100.,(0,0,80,60),None,.2,dict(cpu_ms=150.)))
    h.tick(NS(),(0,0,80,60),0,100.3)
    self.assertEqual(h.report['cpu_ms'],150.)
    self.assertEqual(h.report['model'],'light')


if __name__ == '__main__':
  unittest.main()
