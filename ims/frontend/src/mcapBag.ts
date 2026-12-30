// Read an airside MCAP rosbag into session frames for replay in the widgets.
import { McapIndexedReader } from '@mcap/core';
import { BlobReadable } from '@mcap/browser';
import { decompress as zstdDecompress } from 'fzstd';
import { parse } from '@foxglove/rosmsg';
import { MessageReader } from '@foxglove/rosmsg2-serialization';
import type { SessionFrame, SessionTopic } from './session.ts';

// Every message is decoded into memory, so refuse bags that could exhaust the tab.
const MAX_BAG_MIB = 256;

export interface McapBag {
  /** Epoch ms of the first message (airside system clock). */
  startedAt: number;
  durationMs: number;
  topics: SessionTopic[];
  /** Sorted by `t`, ms since `startedAt`. */
  frames: SessionFrame[];
  /** Topics left out because their messages could not be decoded. */
  skipped: { topic: string; reason: string }[];
}

// Pure-JS zstd: @mcap/support's WASM decoders don't load under Vite, and
// airside records with zstd only.
const decompressHandlers = {
  zstd: (data: Uint8Array, size: bigint) => zstdDecompress(data, new Uint8Array(Number(size))),
};

export async function readMcapBag(file: Blob): Promise<McapBag> {
  if (file.size === 0) throw new Error('file is empty');
  if (file.size > MAX_BAG_MIB * 1024 * 1024) {
    throw new Error(`bag is larger than ${MAX_BAG_MIB} MiB`);
  }

  let reader: McapIndexedReader;
  try {
    reader = await McapIndexedReader.Initialize({
      readable: new BlobReadable(file),
      decompressHandlers,
    });
  } catch (err) {
    // Also hit by a bag whose recorder was killed before writing its index.
    throw new Error(`not a readable MCAP file: ${String(err)}`, { cause: err });
  }

  const decoders = new Map<number, MessageReader>();
  const skipped = new Map<string, string>();
  const topics: SessionTopic[] = [];
  for (const channel of reader.channelsById.values()) {
    const schema = reader.schemasById.get(channel.schemaId);
    topics.push({ name: channel.topic, type: schema?.name ?? 'unknown' });
    if (!schema || schema.encoding !== 'ros2msg' || channel.messageEncoding !== 'cdr') {
      skipped.set(channel.topic, `unsupported encoding ${schema?.encoding ?? 'none'}`);
      continue;
    }
    try {
      const definition = new TextDecoder().decode(schema.data);
      decoders.set(channel.id, new MessageReader(parse(definition, { ros2: true })));
    } catch (err) {
      skipped.set(channel.topic, `bad message definition: ${String(err)}`);
    }
  }

  const frames: SessionFrame[] = [];
  let firstNs: bigint | null = null;
  for await (const message of reader.readMessages()) {
    const decoder = decoders.get(message.channelId);
    if (!decoder) continue;
    firstNs ??= message.logTime;
    const topic = reader.channelsById.get(message.channelId)!.topic;
    try {
      frames.push({
        t: Number(message.logTime - firstNs) / 1e6,
        topic,
        msg: decoder.readMessage(message.data),
      });
    } catch (err) {
      skipped.set(topic, `decode failed: ${String(err)}`);
      decoders.delete(message.channelId);
    }
  }

  return {
    startedAt: firstNs === null ? 0 : Number(firstNs / 1_000_000n),
    durationMs: frames.length ? frames[frames.length - 1].t : 0,
    topics: topics.sort((a, b) => a.name.localeCompare(b.name)),
    frames: frames.filter((f) => !skipped.has(f.topic)),
    skipped: [...skipped].map(([topic, reason]) => ({ topic, reason })),
  };
}
