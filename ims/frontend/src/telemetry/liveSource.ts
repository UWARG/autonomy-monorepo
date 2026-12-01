import ROSLIB from 'roslib';
import { ros } from '../ros.js';
import type { TelemetrySource } from './TelemetrySource';

/**
 * The live rosbridge link. Each subscription gets its own ROSLIB.Topic, so the
 * subscribe requests sent to rosbridge are the same as when hooks built the
 * topics themselves.
 */
export const liveSource: TelemetrySource = {
  live: true,
  now: () => Date.now(),
  subscribe: <T>(topic: string, type: string, cb: (msg: T) => void) => {
    const subscription = new ROSLIB.Topic<T>({ ros, name: topic, messageType: type });
    subscription.subscribe(cb);
    return () => subscription.unsubscribe(cb);
  },
};
