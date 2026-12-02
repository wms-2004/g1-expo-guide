const {join} = require('node:path');

const expected = Array.from({length: 13}, (_, index) => 'wp-' + index).join(',');
const base = new URL(process.env.G1_EXPO_DUPLEX_HTTP || 'http://127.0.0.1:18848');
base.search = '?arrival=server&resume=server';

async function main() {
  if (!process.env.DUPLEX_API_KEY) throw new Error('缺少 Duplex API Key');
  if (base.protocol !== 'http:' || base.hostname !== '127.0.0.1') throw new Error('Duplex 现场服务使用 PC2 回环地址');
  const {runTour} = require(join(process.env.G1_EXPO_DUPLEX_STAGE, 'duplex/tools/headless_tour.cjs'));
  const stop = new AbortController();
  let completed = false;
  try {
    await runTour({
      base,
      apiKey: process.env.DUPLEX_API_KEY,
      signal: AbortSignal.any([stop.signal, AbortSignal.timeout(1_200_000)]),
      options: {mode: 'auto', auto_resume_after_qa: true, auto_next_station: true},
      onEvent(event) {
        const {type, state, response_id: response} = event;
        if (type === 'local.robot_playback' && event.event === 'failed') {
          throw new Error('G1 播放失败，导览已停止放行');
        }
        if (type === 'local.tour_state' || type === 'local.tour_arrival' ||
            type === 'local.fixed_narration' || type === 'local.tour_departing' ||
            (type === 'local.robot_playback' && ['started', 'tail_elapsed', 'interrupted'].includes(event.event))) {
          console.log(JSON.stringify({at: new Date().toISOString(), type, phase: state?.phase,
            station: state?.current_station?.name || event.station, target: state?.target_station?.name,
            completed: state?.completed_station_ids, response, playback: event.event,
            arrival: event.arrival_id, status: event.status, sentence: event.sentence_index,
            played: event.played_samples, queued: event.queued_samples, clock: event.clock_source}));
        }
        if (type === 'local.tour_state' && state.phase === 'route_finished') {
          if (state.current_station?.id !== 'wp-12' || state.completed_station_ids?.join(',') !== expected ||
              state.skipped_station_ids?.length !== 0) {
            throw new Error('F2 结束回执与 13 站次序不符');
          }
          completed = true;
          stop.abort();
        }
      },
    });
  } catch (error) {
    if (!completed || error.name !== 'AbortError') throw error;
  }
  if (!completed) throw new Error('缺少 F2 播完后的路线完成回执');
  console.log(JSON.stringify({at: new Date().toISOString(), type: 'full_route_passed'}));
}

main().catch(error => {
  console.error(error.message);
  process.exitCode = 1;
});
