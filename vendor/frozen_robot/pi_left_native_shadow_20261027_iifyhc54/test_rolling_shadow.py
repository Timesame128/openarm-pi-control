"""Scheduler fault cases; none of these tests connects to hardware."""
import unittest
from rolling_shadow import Chunk, RollingShadow, PERIOD_NS


def chunk(seq=1, obs=0, delay=205_000_000, session='test'):
    # Different values in each row detect accidental first-row repetition.
    return Chunk.from_response(session, dict(sequence=seq, observation_ns=obs,
                               received_ns=obs+delay),
                               [[i/10, -.2, .3, .4, -.5, .6, -1.] for i in range(10)])


class RollingCases(unittest.TestCase):
    def buffer(self):
        # A test ceiling, not a native-action hardware freshness authorization.
        return RollingShadow('test', diagnostic_max_age_ns=600_000_000)

    def test_overlap_205ms_retains_rows_and_all_seven_dimensions(self):
        b=self.buffer(); first=chunk(); b.offer(first, first.received_ns)
        records=[]
        for i in range(5):
            records.append(b.tick(first.received_ns+i*PERIOD_NS))
        second=chunk(2, obs=first.received_ns)
        b.offer(second, second.received_ns)
        records.append(b.tick(first.received_ns+5*PERIOD_NS))
        self.assertEqual([r['row'] for r in records], [0,1,2,3,4,0])
        self.assertEqual([r['sequence'] for r in records], [1,1,1,1,1,2])
        self.assertEqual(records[4]['original_action'], list(first.actions[4]))
        self.assertAlmostEqual(records[4]['native_target_delta']['translation_m'][0], .02)
        self.assertEqual(b.superseded, [(1, [5,6,7,8,9])])
        self.assertTrue(all(not r['execution_eligible'] for r in records))

    def test_inference_outage_never_replays_consumed_rows(self):
        b=RollingShadow('test', diagnostic_max_age_ns=2_000_000_000)
        b.offer(chunk(),205_000_000)
        records=[b.tick(205_000_000+i*PERIOD_NS) for i in range(12)]
        self.assertEqual([r['row'] for r in records[:10]],list(range(10)))
        self.assertEqual([r['kind'] for r in records[10:]], ['hold','hold'])

    def test_age_uses_sensor_timestamp_not_response_time(self):
        b=self.buffer(); c=chunk(delay=550_000_000);b.offer(c,c.received_ns)
        self.assertEqual(b.tick(550_000_000)['row'],0)
        self.assertEqual(b.tick(600_000_000)['row'],1)
        self.assertEqual(b.tick(650_000_000)['reason'],'source_age_exceeds_diagnostic_limit')

    def test_stale_and_cross_session_responses_cannot_replace_live_chunk(self):
        b=self.buffer(); b.offer(chunk(),205_000_000)
        for c in (chunk(),chunk(2),chunk(2,session='different')):
            with self.assertRaises(ValueError):b.offer(c,c.received_ns)
        self.assertEqual(b.tick(205_000_000)['sequence'],1)

    def test_missed_ticks_cannot_create_catch_up_burst(self):
        b=self.buffer();b.offer(chunk(),205_000_000);b.tick(205_000_000)
        b.tick(400_000_000)
        with self.assertRaises(ValueError):b.tick(400_000_001)

    def test_invalid_chunks_and_future_receipts_rejected(self):
        with self.assertRaises(ValueError):
            Chunk.from_response('test',dict(sequence=1,observation_ns=1,received_ns=0),[[0.]*7]*10)
        with self.assertRaises(ValueError):
            Chunk.from_response('test',dict(sequence=1,observation_ns=0,received_ns=1),[[float('nan')]*7]*10)
        with self.assertRaises(ValueError):self.buffer().offer(chunk(),100_000_000)


if __name__=='__main__':unittest.main()
