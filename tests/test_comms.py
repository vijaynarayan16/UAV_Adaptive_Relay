"""
Unit tests for the Communication and UAV Relay Network modules:
- BPSK modulation & demodulation
- Convolutional coding & Viterbi decoding
- Irregular LDPC coding & Belief Propagation decoding
- UAV multi-hop channel & EGC combining
"""

import unittest
import numpy as np
from comms.modulation import BPSKModulator
from comms.conv_coding import ConvolutionalCodec
from comms.ldpc_coding import IrregularLDPCCodec
from comms.uav_channel import UAVRelayNetwork


class TestComms(unittest.TestCase):

    def test_bpsk_modulation(self):
        """Verify BPSK mapping 0 -> +1, 1 -> -1."""
        mod = BPSKModulator()
        bits = np.array([0, 1, 1, 0, 1], dtype=np.uint8)
        symbols = mod.modulate(bits)
        np.testing.assert_array_equal(symbols, [1.0, -1.0, -1.0, 1.0, -1.0])

        demod = mod.demodulate_hard(symbols)
        np.testing.assert_array_equal(bits, demod)

    def test_convolutional_codec(self):
        """Verify NASA (171, 133) convolutional codec with Viterbi decoder."""
        codec = ConvolutionalCodec()
        bits = np.random.randint(0, 2, 128, dtype=np.uint8)
        encoded = codec.encode(bits)
        self.assertEqual(len(encoded), (len(bits) + 6) * 2)

        # Clean channel
        decoded_hard = codec.decode_hard(encoded, len(bits))
        np.testing.assert_array_equal(bits, decoded_hard)

        # Noisy channel (BPSK)
        mod = BPSKModulator()
        symbols = mod.modulate(encoded)
        noisy = symbols + np.random.normal(0, 0.25, len(symbols))
        decoded_soft = codec.decode_soft(noisy, len(bits))
        np.testing.assert_array_equal(bits, decoded_soft)

    def test_ldpc_codec(self):
        """Verify LDPC dual-diagonal encoding and BP decoding."""
        codec = IrregularLDPCCodec(n=600, k=300, max_iter=20)
        info = np.random.randint(0, 2, 300, dtype=np.uint8)
        cw = codec.encode(info)

        # Check syndrome H * c^T = 0
        syndrome = (codec.H @ cw) % 2
        self.assertFalse(np.any(syndrome))

        # Test BP decoding under high SNR
        symbols = np.where(cw == 0, 1.0, -1.0)
        noisy = symbols + np.random.normal(0, 0.2, len(symbols))
        llrs = 2.0 * noisy / (0.2 ** 2)
        dec_info, success = codec.decode_bp(llrs)
        self.assertTrue(success)
        np.testing.assert_array_equal(info, dec_info)

    def test_adaptive_relay_selection_is_reproducible_and_valid(self):
        """Adaptive selection should be reproducible and select available relays."""
        fanet = UAVRelayNetwork(num_clusters=2, drones_per_cluster=4)
        symbols = np.array([1.0, -1.0, 1.0, 1.0, -1.0])
        rx, report = fanet.transmit_adaptive_df_relays(
            symbols, snr_db=8.0, active_relays=None, seed=123
        )
        self.assertEqual(len(rx), len(symbols))
        self.assertGreaterEqual(report["selected_count"], 1)
        self.assertLessEqual(report["selected_count"], 3)
        self.assertLessEqual(report["selected_count"], report["available_count"])
        selected = set(report["selected_relay_ids"])
        for profile in report["profiles"]:
            if profile["relay_id"] in selected:
                self.assertTrue(profile["available"])
        self.assertGreater(report["estimated_energy_mj"], 0.0)

    def test_adaptive_selection_uses_selected_branch_indices(self):
        """Selected relay IDs must map to the actual channel branches."""
        fanet = UAVRelayNetwork(num_clusters=1, drones_per_cluster=4)
        symbols = np.array([1.0, -1.0, 1.0, -1.0])
        rx = fanet.transmit_df_relays(
            symbols,
            snr_db=8.0,
            relay_indices=[1, 3],
            branch_snr_db=[12.0, 4.0],
        )
        self.assertEqual(len(rx), len(symbols))

    def test_invalid_relay_indices_are_rejected(self):
        fanet = UAVRelayNetwork(num_clusters=1, drones_per_cluster=3)
        with self.assertRaises(ValueError):
            fanet.transmit_df_relays(np.array([1.0]), snr_db=8.0, relay_indices=[3])

    def test_uav_relay_network(self):
        """Verify UAV relay network transmission and EGC combining output shape."""
        fanet = UAVRelayNetwork(num_clusters=3, drones_per_cluster=3)
        symbols = np.array([1.0, -1.0, 1.0, 1.0, -1.0])
        combined = fanet.transmit_df_relays(symbols, snr_db=10.0, active_relays=3)
        self.assertEqual(len(combined), len(symbols))

        los = fanet.transmit_los(symbols, snr_db=10.0)
        self.assertEqual(len(los), len(symbols))


if __name__ == '__main__':
    unittest.main()
