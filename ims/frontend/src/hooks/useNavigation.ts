import { useEffect, useState } from 'react';
import { useTelemetrySource } from '../telemetry/TelemetrySource';
import type { PositionMessage } from '../types';

/** What the position controller is sending the FC, after obstacle avoidance. */
const SETPOINT_TOPIC = 'mavros/setpoint_raw/global';
/** The waypoint the engine wants to reach (before avoidance). */
const TARGET_TOPIC = 'position_controller/target';
/** The ordered lap waypoints, latched by the engine's LoadWaypointList. */
const WAYPOINTS_TOPIC = 'engine/waypoints';

/** The controller publishes at 10 Hz while armed in GUIDED. */
const SETPOINT_STALE_MS = 1000;
/** The engine republishes its target every 500 ms tick. */
const TARGET_STALE_MS = 1500;

interface GlobalPositionTarget {
  latitude: number;
  longitude: number;
  altitude: number;
}

interface Coordinate {
  lat: number;
  lon: number;
  alt: number;
}

/** airside_interfaces/PositionTarget: the target plus the path to it, which is not used here. */
interface PositionTarget {
  target: Coordinate;
}

export interface NavigationState {
  /** Latest position setpoint; altitude is relative to home. */
  setpoint?: PositionMessage;
  setpointStale: boolean;
  /** Latest engine position target; altitude is relative to home. */
  target?: PositionMessage;
  targetStale: boolean;
  /** Lap waypoints in flight order, once the engine has loaded them. */
  waypoints: PositionMessage[];
}

const isFiniteCoord = (c: PositionMessage) =>
  Number.isFinite(c.lat) && Number.isFinite(c.lon) && Number.isFinite(c.alt);

export default function useNavigation(): NavigationState {
  const source = useTelemetrySource();
  const [setpoint, setSetpoint] = useState<{ value: PositionMessage; at: number }>();
  const [target, setTarget] = useState<{ value: PositionMessage; at: number }>();
  const [waypoints, setWaypoints] = useState<PositionMessage[]>([]);
  const [now, setNow] = useState(() => source.now());

  useEffect(() => {
    const onSetpoint = (msg: GlobalPositionTarget) => {
      const value = { lat: msg.latitude, lon: msg.longitude, alt: msg.altitude };
      if (isFiniteCoord(value)) setSetpoint({ value, at: source.now() });
    };
    const onTarget = (msg: PositionTarget) => {
      const t = msg.target;
      if (!t) return;
      const value = { lat: t.lat, lon: t.lon, alt: t.alt };
      if (isFiniteCoord(value)) setTarget({ value, at: source.now() });
    };
    const onWaypoints = (msg: { waypoints: Coordinate[] }) => {
      setWaypoints(msg.waypoints.map((w) => ({ lat: w.lat, lon: w.lon, alt: w.alt })).filter(isFiniteCoord));
    };

    const unsubscribeSetpoint = source.subscribe<GlobalPositionTarget>(
      SETPOINT_TOPIC,
      'mavros_msgs/GlobalPositionTarget',
      onSetpoint,
    );
    const unsubscribeTarget = source.subscribe<PositionTarget>(
      TARGET_TOPIC,
      'airside_interfaces/PositionTarget',
      onTarget,
    );
    const unsubscribeWaypoints = source.subscribe<{ waypoints: Coordinate[] }>(
      WAYPOINTS_TOPIC,
      'airside_interfaces/WaypointList',
      onWaypoints,
    );
    const tick = setInterval(() => setNow(source.now()), 250);

    return () => {
      clearInterval(tick);
      unsubscribeSetpoint();
      unsubscribeTarget();
      unsubscribeWaypoints();
    };
  }, [source]);

  return {
    setpoint: setpoint?.value,
    setpointStale: !setpoint || now - setpoint.at > SETPOINT_STALE_MS,
    target: target?.value,
    targetStale: !target || now - target.at > TARGET_STALE_MS,
    waypoints,
  };
}
