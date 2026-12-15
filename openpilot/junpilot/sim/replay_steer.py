"""준파일럿 로그 재생: 실제로 달린 로그(rlog)의 차 상태·오파 명령을 지금 코드의 PV5 조향 제어(carcontroller)에 다시 넣어,
그때 차에 보낸 조향 각도·조향 힘과 지금 코드라면 보냈을 값을 비교한다. GPU 없이 CPU로 돈다.

한계: 기록된 핸들·차 움직임을 그대로 쓰므로, 새 코드 때문에 차가 다르게 움직였을 때의 '그다음'은 재현하지 않는다.
'그 순간 얼마나 다르게 돌리려 했나·얼마나 버텼나'를 보는 도구다.

사용: python -m openpilot.junpilot.sim.replay_steer <rlog> [시작 HH:MM:SS] [끝 HH:MM:SS]
"""
import datetime
import sys

KST = datetime.timezone(datetime.timedelta(hours=9))
from unittest import mock


def replay(path: str, start: str = "", end: str = "", every: int = 25):
  from openpilot.tools.lib.logreader import LogReader
  from opendbc.car.hyundai import carcontroller as hcc
  from opendbc.car import structs

  msgs = list(LogReader(path))
  off = next((m.clocks.wallTimeNanos / 1e9 - m.logMonoTime / 1e9 for m in msgs if m.which() == 'clocks'), 0.0)
  cp_msg = next(m.carParams for m in msgs if m.which() == 'carParams')
  CP = structs.CarParams.from_dict(cp_msg.to_dict()) if hasattr(structs.CarParams, "from_dict") else cp_msg

  with mock.patch.object(hcc.CarController, "create_canfd_msgs", return_value=[], create=True), \
       mock.patch.object(hcc, "CANPacker", mock.MagicMock()):
    ctrl = hcc.CarController(mock.MagicMock(), CP)
    cs = mock.MagicMock()
    cc = None
    rows = []
    n = 0
    for m in msgs:
      w = m.which()
      if w == 'carControl':
        cc = m.carControl
      elif w == 'carState' and cc is not None:
        cs.out = m.carState
        try:
          ctrl.update(cc, cs, m.logMonoTime)
        except Exception as e:  # 조향 계산 뒤 CAN 만드는 부분은 재생에서 의미 없음
          if n == 0:
            print("참고: CAN 생성 단계 건너뜀 -", type(e).__name__, e)
        n += 1
        if n % every == 0:
          wt = (datetime.datetime.fromtimestamp(m.logMonoTime / 1e9 + off, KST)).strftime('%H:%M:%S.%f')[:11]
          rows.append((wt, m.carState.vEgo * 3.6, cc.actuators.steeringAngleDeg, ctrl.apply_angle_last, ctrl.angle_gain,
                       m.carState.steeringAngleDeg, m.carState.steeringTorque))
  logged = {}
  st = None
  for m in msgs:
    if m.which() == 'carOutput':
      wt = (datetime.datetime.fromtimestamp(m.logMonoTime / 1e9 + off, KST)).strftime('%H:%M:%S.%f')[:10]
      logged[wt] = m.carOutput.actuatorsOutput.steeringAngleDeg
  print("시각         속도 | 오파목표  그때보낸각  지금코드각  지금힘 | 핸들각  운전자토크")
  for wt, v, tgt, ang, gain, act, tq in rows:
    if (start and wt < start) or (end and wt > end):
      continue
    old = logged.get(wt[:10], float('nan'))
    print(f"{wt} {v:4.0f} | {tgt:+7.1f}  {old:+8.1f}  {ang:+8.1f}  {gain:6.0f} | {act:+6.1f}  {tq:+6.0f}")


if __name__ == "__main__":
  replay(*sys.argv[1:4])
