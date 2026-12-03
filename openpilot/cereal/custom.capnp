using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  dec @0 :DynamicExperimentalControl;
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;
  accelController @8 :AccelController;
  teslaTrafficControl @9 :TeslaTrafficControlPlan;

  struct DynamicExperimentalControl {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;
    teslaTarget @2 :Float32; # Independent Tesla cruise set speed in m/s; zero when unavailable.

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }

  struct AccelController {
    enabled @0 :Bool;
    active @1 :Bool;
    shadowOnlyDEPRECATED @2 :Bool;
    profile @3 :Profile;
    state @4 :State;

    enum Profile {
      eco @0;
      normal @1;
      sport @2;
    }

    enum State {
      inactive @0;
      free @1;
      restrict @2;
      hold @3;
      release @4;
      stopHold @5;
    }
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitched @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    bigModelReady @25;
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;
  dynamicTxRules @6 :List(DynamicTxRule);

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct DynamicTxRule {
    bus @0 :UInt8;
    addr @1 :UInt16;
    len @2 :UInt8;
    requireEngaged @3 :Bool;
    minIntervalMs @4 :UInt16;
  }

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  flags @1 :UInt32;  # Optional car-module runtime flags (Tesla split-control ownership).
  # Retired visualization field; retain ordinal/type for recorded-log compatibility.
  teslaRoadContext @2 :TeslaRoadContext;
  teslaTrafficControl @3 :TeslaTrafficControl;
  laneChangeLeftAllowed @4 :Bool;
  laneChangeRightAllowed @5 :Bool;
  laneChangeLeftObstacle @6 :Bool;
  laneChangeRightObstacle @7 :Bool;
  laneChangeLeftBlockReasons @8 :List(Text);
  laneChangeRightBlockReasons @9 :List(Text);
  laneChangeLeftIgnoredReasons @10 :List(Text);
  laneChangeRightIgnoredReasons @11 :List(Text);
  laneChangeDisabledChecks @12 :List(Text);
  laneTurnLeftBlocked @13 :Bool;
  laneTurnRightBlocked @14 :Bool;
  # Raw CH lane gate inputs; reason text (@8..@12) is left empty and built on demand by ch_lane_gate.describe_lane_gate.
  teslaLaneGate @15 :TeslaLaneGate;
}

struct TeslaLaneGate {
  laneStatusFresh @0 :Bool;
  laneStatusSeen @1 :Bool;
  laneStatus @2 :UInt8;
  requestStatus @3 :UInt8;
  autoLaneStatusFresh @4 :Bool;
  autoLaneStatus @5 :UInt8;
  disabledChecksMask @6 :UInt8;  # ch_lane_gate.CHECK_BITS
  navOwned @7 :Bool;
  # Panda bus 1 CH CAN (TeslaChCan) debug state; direction codes are 0 none, 1 left, 2 right.
  chEnabled @8 :Bool;
  turnSignalEnabled @9 :Bool;  # 0x24A may pulse 0x249 (CarParamsSP CH_TURN_SIGNAL)
  turnIntent @10 :UInt8;  # last 8-byte 0x24A data[7] & 3
  turnIntentFresh @11 :Bool;
  turnArmed @12 :Bool;  # a neutral 0x24A was seen; the next request may pulse
  turnPending @13 :UInt8;  # requested or pulsing direction
  rejectedFrames @14 :UInt32;  # bus 1 0x24A / 0x247 / 0x399 / 0x5D9 / 0x389 frames whose length is not 8
  # CH diagnostics. Stale values stay readable next to their fresh flag.
  plannerState @15 :UInt8;  # 0x24A DAS_plannerState: 5 wait for side obstacle, 6 wait for forward obstacle
  offsetSide @16 :UInt8;  # 0x24A DAS_offsetSide: 0 none, 1 right object, 2 left object, 3 both
  visualDebugFresh @17 :Bool;  # 0x24A within 750 ms
  alcInternalState @18 :UInt8;  # 0x247 DAS_alcInternalState (laneStatusFresh)
  behaviorReport @19 :UInt8;  # 0x247 DAS_behaviorReport (laneStatusFresh)
  leftLaneTargetDx @20 :Float32;  # 0x5D9 mux 4 DAS_closestLeftLaneTargetDx in m; 0 = NO_TARGET
  rightLaneTargetDx @21 :Float32;  # 0x5D9 mux 4 DAS_closestRightLaneTargetDx in m; 0 = NO_TARGET
  carLogMux4Fresh @22 :Bool;  # 0x5D9 mux 4 within 2.5 s (each mux repeats at ~1 Hz)
  carLogAlcState @23 :UInt8;  # 0x5D9 mux 0 bits 15..17
  carLogAlcAbortReason @24 :UInt8;  # 0x5D9 mux 0 bits 11..14
  carLogMux0Fresh @25 :Bool;  # 0x5D9 mux 0 within 2.5 s
  ppOffsetDesiredM @26 :Float32;  # 0x389 DAS_ppOffsetDesiredRamp in m; 0 when never seen
  status2Fresh @27 :Bool;  # 0x389 within 750 ms
  nearSideTargetLeft @28 :Bool;
  nearSideTargetRight @29 :Bool;
  gpsPositionValid @30 :Bool;
  gpsLatitude @31 :Float64;
  gpsLongitude @32 :Float64;
  gpsAccuracyM @33 :Float32;
  gpsMotionValid @34 :Bool;
  gpsHeadingDeg @35 :Float32;
  gpsSpeedKph @36 :Float32;
  gpsHdop @37 :Float32;
  # 0x239 DAS_lanes (bus 1, 8 B, 10 Hz); zero until first seen, stale values stay readable next to lanesFresh.
  lanesFresh @38 :Bool;  # within 750 ms
  leftLaneExists @39 :Bool;
  rightLaneExists @40 :Bool;
  virtualLaneWidth @41 :Float32;  # m: 2.0 + 0.3125 * raw (check virtualLaneViewRange > 0)
  virtualLaneViewRange @42 :UInt8;  # m
  virtualLaneC0 @43 :Float32;  # m: 0.035 * raw - 3.5
  leftLineUsage @44 :UInt8;
  rightLineUsage @45 :UInt8;
  leftFork @46 :UInt8;
  rightFork @47 :UInt8;
  # 0x5D9 mux 4 in-lane targets (carLogMux4Fresh)
  leadTargetDx @48 :Float32;  # closestInLaneTargetDx in m (0 = NO_TARGET)
  secondLeadTargetDx @49 :Float32;  # secondInLaneTargetDx in m (0 = NO_TARGET)
  leadTargetVxRel @50 :Float32;  # closestInLaneTargetVxRel in m/s
  leadTargetVxRelValid @51 :Bool;
  # 0x309 / 0x2F8 true sample ages at publish time (ms); 0 when never seen
  gpsPositionAgeMs @52 :UInt32;
  gpsMotionAgeMs @53 :UInt32;
  # Auto-overtake status (populated by Part 2)
  autoOvertakeState @54 :UInt8;
  autoOvertakeDirection @55 :UInt8;
  autoOvertakeReason @56 :UInt8;

  gpsPositionSeq @57 :UInt32;  # accepted 0x309 frames, including stationary repeats with identical coordinates
  gpsPositionMonoTime @58 :UInt64;  # can logMonoTime (CLOCK_BOOTTIME ns) of the last accepted 0x309 frame; 0 = none
  carLogMux4MonoTime @59 :UInt64;  # can logMonoTime (CLOCK_BOOTTIME ns) of last 0x5D9 mux 4; 0 = none
  blindSpotClearLeft @60 :Bool;
  blindSpotClearRight @61 :Bool;
  navDriverPaused @62 :Bool;
  # Native Panda bus 2 0x39B DAS_blindSpotRear{Left,Right}: 0 none / stale / SNA, 1 level 1, 2 level 2.
  blindSpotLevelLeft @63 :UInt8;
  blindSpotLevelRight @64 :UInt8;
  # ch_lane_gate side verdict per side: 0 OBSTACLE, 1 FORBIDDEN, 2 UNKNOWN, 3 OPEN, 4 CONFIRMED (lower is more restrictive).
  sideLevelLeft @65 :UInt8;
  sideLevelRight @66 :UInt8;
  # A mux 4 side target <= 12 m (or its vanish / jump away) within 3.5 s, or a blind-spot warning within 1.5 s (self-initiated actions).
  recentlyObstructedLeft @67 :Bool;
  recentlyObstructedRight @68 :Bool;
}

struct TeslaRoadContext {
  available @0 :Bool;
  trafficLightColor @1 :UInt8;
  stopLineDistance @2 :Float32;
}

struct TeslaTrafficControl {
  available @0 :Bool;
  validForControl @1 :Bool;
  sourceBus @2 :UInt8;
  dlc @3 :UInt8;
  featureState @4 :UInt8;
  stateMachine @5 :UInt8;
  controlSource @6 :UInt8;
  controlType @7 :UInt8;
  distance @8 :Float32;
  lightState @9 :UInt8;
  continuationReason @10 :UInt8;
  confirmationType @11 :UInt8;
  warningSuppressionReason @12 :UInt8;
  unavailableReason @13 :UInt8;
  visionLight @14 :Bool;
  visionSign @15 :Bool;
  visionRoadMarking @16 :Bool;
  visionLine @17 :Bool;
  frameMonoTime @18 :UInt64;
  quality @19 :UInt8;
  rawAddress @20 :UInt32;
  rawPayload @21 :Data;
}

struct TeslaTrafficControlPlan {
  mode @0 :UInt8;
  phase @1 :UInt8;
  active @2 :Bool;
  shadow @3 :Bool;
  applied @4 :Bool;
  shouldStop @5 :Bool;
  remainingDistance @6 :Float32;
  stopReference @7 :Float32;
  lightState @8 :UInt8;
  sourceBus @9 :UInt8;
  quality @10 :UInt8;
  constraintAccel @11 :Float32;
  action @12 :UInt8;
  baseATarget @13 :Float32;
  finalATarget @14 :Float32;
  startRequested @15 :Bool;
  startApplied @16 :Bool;
  startBlockReason @17 :UInt8;
  eventId @18 :UInt32;
  terminalCatchActive @19 :Bool;
  rawDistance @20 :Float32;
  stopSessionId @21 :UInt32;
  directionUnknown @22 :Bool;
  driverOverrideActive @23 :Bool;
  canRemaining @24 :Float32;
  stationInnovation @25 :Float32;
  stopControlAllowed @26 :Bool;
  rawObservationFresh @27 :Bool;
  rawObservationAgeMs @28 :Float32;
  stopDirectionUnknown @29 :Bool;
  stopSafetyAllowed @30 :Bool;  # All STOP gates except raw CAN freshness.
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  blendfulCurvature @3 :Float32;
  blendfulTrust @4 :Float32;
  modelCurvature @5 :Float32;
  blendfulGoingAround @6 :Bool;
  blendfulLeftProb @7 :Float32;
  blendfulRightProb @8 :Float32;
  blendfulLaneWidth @9 :Float32;

  # Phone NPU (xlink Chipmunk, TCP 7070) uplink metadata and per-frame status.
  bigActionT @10 :List(Float32);   # [lat, long] action_t sent to the phone
  desireClass @11 :UInt8;          # DH.desire level; bigmodeld derives the pulse edge
  bigLatencyMs @12 :Float32;       # reply arrival - timestamp_eof, 0 = no reply used this frame
  cameraToModelMs @13 :Float32;    # timestamp_eof -> modeld frame receive
  bigLateReplyMs @14 :Float32;     # most recent late reply round trip since last publish
  bigLateReplyCount @15 :UInt16;
  bigStages @16 :BigStageTimes;
  bigSource @17 :BigSource;
  navLaneChange @21 :Int8;        # one-frame stalk request: -1 left, 1 right, 0 none
  navigationModel @19 :Bool;      # adopted phone frame uses a navigation-capable model
  navigationActive @20 :Bool;     # adopted frame used fresh navigation inputs
  bigDeadlineMs @18 :Float32;      # reply deadline relative to timestamp_eof, 0 = did not wait

  struct BigStageTimes {
    captureMs @0 :Float32;
    warpMs @1 :Float32;
    pairWaitMs @2 :Float32;
    encodeMs @3 :Float32;
    sendMs @4 :Float32;
    replyWaitMs @5 :Float32;
    phoneTotalMs @6 :Float32;
  }

  enum BigSource {
    off @0;
    big @1;
    warmup @2;
    linkDown @3;
    timeout @4;
    late @5;
    zeroOutput @6;
  }

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct TrafficRadarState @0xcb9fd56c7057593a {
  # Legacy-named independent traffic-control target. It is never a physical
  # vehicle and must not be forwarded to radarState, modelV2, FCW, car state,
  # or vehicle CAN.
  targetPresent @0 :Bool;
  oemTargetDistance @1 :Float32;
  targetRelativeVelocity @2 :Float32;
  targetRelativeAcceleration @3 :Float32;
  distanceToStopPoint @4 :Float32;
  phase @5 :UInt8;
  lightState @6 :UInt8;
  sourceBus @7 :UInt8;
  quality @8 :UInt8;
  confidence @9 :Float32;
  eventId @10 :UInt32;
  publishMonoTime @11 :UInt64;
  controlAllowed @12 :Bool;
  suppressedByPhysicalLead @13 :Bool;  # Deprecated; traffic control does not consume radarState.
  shouldStop @14 :Bool;
  plannerStartRequested @15 :Bool;
  mode @16 :UInt8;
  rawGreenSeen @17 :Bool;
  releaseEligible @18 :Bool;
  eventContinuous @19 :Bool;
  eventTransitionReason @20 :UInt8;
  eventTransitionSeq @21 :UInt32;
  rawDistance @22 :Float32;
  observationAgeMs @23 :Float32;
  stopSessionId @24 :UInt32;
  directionUnknown @25 :Bool;
  driverOverrideActive @26 :Bool;
  canRemaining @27 :Float32;
  stationInnovation @28 :Float32;
  stopControlAllowed @29 :Bool;
  rawObservationFresh @30 :Bool;
  stopDirectionUnknown @31 :Bool;
  stopSafetyAllowed @32 :Bool;  # All STOP gates except raw CAN freshness.
}

struct BigModelReply @0xc2243c65e0340384 {
  # BGM1 REPLY forwarded by bigmodeld to modeld (wire layout in bigmodeld/frame_codec.h)
  tEof @0 :UInt64;
  flags @1 :UInt16;            # bit0 = phone started a new sequence, bit1 = zero image pair used
  outputs @2 :List(Float32);   # outputs[0:2066)
  stages @3 :ModelDataV2SP.BigStageTimes;
}

# Retired ESP32 BLE CH bridge: no publisher since card reads CH frames from Panda bus 1. Kept for old-log replay.
struct BleTurnIntent @0x9ccdc8676701b412 {
  direction @0 :Direction;
  receivedNanos @1 :UInt64;
  sourceAddress @2 :Text;
  chAddress @3 :UInt32;
  chData @4 :Data;
  chFlags @5 :UInt8;
  chReceivedNanos @6 :UInt64;
  sourceMillis @7 :UInt32;
  laneChangeState @8 :UInt8;
  laneChangeReceivedNanos @9 :UInt64;
  requestedBehaviorStatus @10 :UInt8;
  autoLaneChangeState @11 :UInt8;
  autoLaneChangeReceivedNanos @12 :UInt64;
  enum Direction {
    none @0;
    left @1;
    right @2;
  }
}

struct NavStateSP @0xcd96dafb67a082d0 {
  # 导航状态（BGM1 REPLY 的 NavExt 8304 → 车机）：每条 REPLY 一条，20 Hz，记 rlog。
  # 单位口径：定点字段换算成 SI 浮点（名字里的单位即存的值）；整数编码字段保留线上原值
  # （无效哨兵原样保留，如 distanceToManeuverM 的 0xFFFFFFFF）；浮点字段用 NaN 表示线上
  # 0xFFFF 无效（0 是有效值，不能拿 0 表示缺失）。CURVE 点不含经纬度（决策 17）。
  frameIndex @0 :UInt32;
  timestampEofNs @1 :UInt64;

  phoneLocationOk @2 :Bool; # nav_health_flags bit0；手机精确位置有效
  routeOk @3 :Bool;        # bit1
  navOk @4 :Bool;          # bit2
  rerouting @5 :Bool;      # bit3

  hasNavState @6 :Bool;         # present_flags bit0（位 0 ⇒ 对应子结构全 0）
  hasRoadAttributes @7 :Bool;   # bit1
  hasCurveAhead @8 :Bool;       # bit2
  hasNavDebug @9 :Bool;         # bit3

  navState @10 :NavState;
  roadAttributes @11 :RoadAttributes;
  curveAhead @12 :CurveAhead;
  navDebug @13 :NavDebug;

  struct NavState {
    status @0 :Status;
    maneuverType @1 :UInt8;           # Valhalla 0–45；255 无效
    nextManeuverType @2 :UInt8;
    roundaboutExitIndex @3 :UInt8;
    distanceToManeuverM @4 :UInt32;   # 0xFFFFFFFF 无效
    routeRemainingM @5 :UInt32;       # 0xFFFFFFFF 无效
    routeRemainingSeconds @6 :UInt32; # 0xFFFFFFFF 无效
    ageMs @7 :UInt16;                 # 0xFFFE 饱和；0xFFFF 未知/无效
    navMapFed @8 :Bool;               # nav_input_flags bit0
    navigationFed @9 :Bool;           # bit1
    onRoute @10 :Bool;                # bit2
    offRouteDistanceM @11 :UInt8;     # 255 无效
    # 线上 0.01°；NaN = 0xFFFF 无效。没有 hasNavState 时默认 0，消费者必须先看 has*。
    headingDeg @12 :Float32;

    enum Status {
      notRunning @0;
      idle @1;
      navigating @2;
      rerouting @3;
      positionLost @4;
      arrived @5;
      mapMissing @6;
      fault @7;
    }
  }

  struct RoadAttributes {
    speedLimitKph @0 :UInt8;              # 0 无数据；254 无限速
    speedLimitSource @1 :UInt8;           # 0 无 · 1 OSM 显式 · 2 隐含/默认 · 3 其他
    speedLimitAheadKph @2 :UInt8;         # 0 无数据
    speedLimitAheadDistanceM @3 :UInt16;  # 0xFFFF 无效
    roadClass @4 :UInt8;                  # 255 无效
    ramp @5 :Bool;                        # road_edge_flags bit0
    tunnel @6 :Bool;                      # bit1
    bridge @7 :Bool;                      # bit2
    roundabout @8 :Bool;                  # bit3
    toll @9 :Bool;                        # bit4
    oneway @10 :Bool;                     # bit5
    laneCount @11 :UInt8;                 # 0 未知
    matchDistanceM @12 :Float32;          # 线上 0.1 m；NaN = 0xFFFF 未匹配
    matchTrusted @13 :Bool;               # bit7
    ageMs @14 :UInt16;                    # 0xFFFE 饱和；0xFFFF 未知/无效
  }

  struct CurveAhead {
    pointCount @0 :UInt8;                 # 0–120；与 curvaturesPerM 长度一致
    maxLateralAccelerationMPerS2DEPRECATED @1 :Float32;
    horizonDistanceM @2 :UInt16;          # 派生可用前方距离 m
    ageMs @3 :UInt16;                     # 0xFFFE 饱和；0xFFFF 未知/无效
    pointsDEPRECATED @4 :List(CurvePointDEPRECATED);  # 旧 v4 字段
    alongRoute @5 :Bool;                  # curve_flags bit0：点沿路线取
    roadLookahead @6 :Bool;               # bit1：沿当前道路前扫（无路线）
    smoothed @7 :Bool;                    # bit2：曲率已平滑（0 = 原始曲率）
    spacingM @8 :UInt8;                   # 采样间距 m（典型 10；0 无效）
    firstOffsetM @9 :Float32;             # 线上 0.1 m（有符号）；NaN = INT16_MIN 无效
    curvaturesPerM @10 :List(Float32);    # 1/m（左转+ / 右转- / 直0；NaN = INT16_MIN 无效）

    struct CurvePointDEPRECATED {
      distanceAlongRouteM @0 :UInt16;
      targetSpeedKph @1 :UInt8;
      curvaturePerM @2 :Float32;
    }
  }

  struct NavDebug {
    renderDurationUs @0 :UInt16;          # 0xFFFF 无效（饱和 65534）
    mapMatchDurationUs @1 :UInt16;        # 0xFFFF 无效
    routeComputeDurationMs @2 :UInt16;    # 0xFFFF 无效
    navCpuUsagePercent @3 :UInt8;         # 254 饱和，255 无效
  }
}

struct GpsLocationSP @0xb057204d7deadf3f {
  latitude @0 :Float64;
  longitude @1 :Float64;
  speed @2 :Float32;
  bearingDeg @3 :Float32;
  horizontalAccuracy @4 :Float32;  # m
  bearingAccuracyDeg @5 :Float32;
  hasFix @6 :Bool;
  gpsOK @7 :Bool;  # a raw fix arrived in the last 2 s
  fused @8 :Bool;  # false while passing the raw fix through
}

struct RouteLaneAdvice @0xbd443b539493bc68 {
  sampleMonoTime @0 :UInt64; # C3 boot time of the correlated companion request
  direction @1 :Int8; # -1 left, 0 hold, 1 right
  confirmedCrossing @2 :Int8;
  crossingMonoTime @7 :UInt64;
  pathId @3 :Int64;
  groupId @4 :Int64;
  segment @5 :Int32;
  link @6 :Int32;
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
