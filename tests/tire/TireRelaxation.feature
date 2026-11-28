# --- front-matter:toml ---
model = "TireRelaxationScalarHarness.slx"
[inputs]
SlipRatio = "SlipRatio"
SlipAngle = "SlipAngle"
CamberAngle = "CamberAngle"
NormalLoad = "NormalLoad"
RoadGripScale = "RoadGripScale"
RoadMuLimit = "RoadMuLimit"
TransportSpeed = "TransportSpeed"
[outputs]
Fx = "TireForceXWheel"
Fy = "TireForceYWheel"
Util = "MuUtilization"
# --- end front-matter ---

Feature: MF62 relaxation component behavior through scalar test ports

Scenario: Combined slip reaches steady state
  Given inputs
    * SlipRatio = step(0 -> 0.02 @ 100ms)
    * SlipAngle = step(0 -> 0.01 @ 100ms)
    * CamberAngle = const(0)
    * NormalLoad = const(667.233)
    * RoadGripScale = const(1)
    * RoadMuLimit = const(50)
    * TransportSpeed = const(10)
  When simulate for 1s in Normal mode
  Then outputs
    * FxSettled: Fx == [500 .. 560] when t > 500ms
    * FySettled: Fy == [-250 .. -180] when t > 500ms
    * UtilBounded: Util == [0 .. 1]

Scenario: Unloaded tires generate zero force
  Given inputs
    * SlipRatio = const(0.02)
    * SlipAngle = const(0.01)
    * CamberAngle = const(0)
    * NormalLoad = const(0)
    * RoadGripScale = const(1)
    * RoadMuLimit = const(1)
    * TransportSpeed = const(0)
  When simulate for 1s in Normal mode
  Then outputs
    * FxZero: Fx == 0
    * FyZero: Fy == 0
    * UtilZero: Util == 0

Scenario: Zero grip generates zero force
  Given inputs
    * SlipRatio = const(0.02)
    * SlipAngle = const(0.01)
    * CamberAngle = const(0)
    * NormalLoad = const(667.233)
    * RoadGripScale = const(0)
    * RoadMuLimit = const(1)
    * TransportSpeed = const(-10)
  When simulate for 1s in Normal mode
  Then outputs
    * FxZero: Fx == 0
    * FyZero: Fy == 0

