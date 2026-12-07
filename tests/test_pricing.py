"""LLM pricing (orbit_ros/pricing.py): prices only from configs/pricing.json, cost per call from recorded usage, spending cap."""
import datetime, json, os, tempfile, unittest
from orbit_ros import pricing
from orbit_ros.pricing import load_pricing, price_for, call_cost, CostCappedClient, CostCapReached, PricingError, default_pricing_path
from orbit_ros.llm import ScriptedClient


PRICE = {"provider": "p", "model": "m", "input": 1.0, "output": 10.0, "cached_input": 0.1, "source_url": "https://example.org/pricing", "retrieved": "2026-10-18"}

def write_pricing(entries, currency="USD"):
    d = tempfile.mkdtemp(); p = os.path.join(d, "pricing.json")
    with open(p, "w") as f: json.dump({"currency": currency, "models": entries}, f)
    return p

class PricingTests(unittest.TestCase):
    def test_shipped_pricing_file_is_valid_and_sourced(self):
        pr = load_pricing(default_pricing_path())
        for (prov, model), e in pr["entries"].items():
            self.assertTrue(e["source_url"].startswith("https://")); self.assertRegex(e["retrieved"], r"^\d{4}-\d{2}-\d{2}$")
    def test_entries_without_source_or_price_are_rejected(self):
        for bad in ({**PRICE, "source_url": ""}, {k: v for k, v in PRICE.items() if k != "retrieved"}, {**PRICE, "input": -1}, {**PRICE, "output": "3"}):
            with self.assertRaises(PricingError): load_pricing(write_pricing([bad]))
        with self.assertRaises(PricingError): load_pricing(write_pricing([PRICE], currency=""))
    def test_unknown_model_has_no_price(self):
        pr = load_pricing(write_pricing([PRICE]))
        self.assertIsNotNone(price_for(pr, "p", "m")); self.assertIsNone(price_for(pr, "p", "other")); self.assertIsNone(price_for(None, "p", "m"))

class CallCostTests(unittest.TestCase):
    def test_formula(self):
        u = {"input_tokens": 1_000_000, "cached_tokens": 400_000, "output_tokens": 100_000, "reasoning_tokens": 50_000}
        self.assertAlmostEqual(call_cost(u, PRICE), 0.6 * 1.0 + 0.4 * 0.1 + 0.15 * 10.0)
        self.assertAlmostEqual(call_cost({"input_tokens": 10, "output_tokens": 0}, PRICE), 10 / 1e6)
        self.assertIsNone(call_cost({"input_tokens": None, "output_tokens": 5}, PRICE))
        self.assertAlmostEqual(call_cost({"input_tokens": 100, "output_tokens": 0, "cached_tokens": 500}, PRICE), 100 * 0.1 / 1e6)   # cached <= input
    def test_tiers(self):
        p = {**PRICE, "tier_threshold_tokens": 200_000, "input_above_threshold": 2.0, "output_above_threshold": 20.0}
        self.assertAlmostEqual(call_cost({"input_tokens": 300_000, "output_tokens": 0}, p), 0.6)
        self.assertAlmostEqual(call_cost({"input_tokens": 100_000, "output_tokens": 0}, p), 0.1)

class CapTests(unittest.TestCase):
    def client(self, out_tokens=100_000):
        c = ScriptedClient(lambda p, t: "{}"); real = c.complete
        def complete(prompt, tag="", images=None):
            r = real(prompt, tag); c.usage_events[-1].update(input_tokens=0, output_tokens=out_tokens); return r
        c.complete = complete; return c
    def test_cap_refuses_before_sending(self):
        inner = self.client(); cc = CostCappedClient(inner, PRICE, 2.5)     # each call costs 1.0
        for _ in range(3): cc.complete("x")
        with self.assertRaises(CostCapReached): cc.complete("x")
        self.assertEqual(len(inner.prompts), 3); self.assertEqual(cc.refused, 1); self.assertAlmostEqual(cc.spent(), 3.0)
    def test_unknown_usage_fails_closed(self):
        inner = ScriptedClient(lambda p, t: "{}"); cc = CostCappedClient(inner, PRICE, 100.0)
        inner.usage_events.append({"tag": "x", "input_tokens": None, "output_tokens": None})
        with self.assertRaises(CostCapReached): cc.complete("x")
    def test_no_price_no_cap(self):
        with self.assertRaises(PricingError): CostCappedClient(ScriptedClient(lambda p, t: "{}"), None, 1.0)
        with self.assertRaises(PricingError): CostCappedClient(ScriptedClient(lambda p, t: "{}"), PRICE, 0)


class ValidityTests(unittest.TestCase):
    def test_l7_price_validity(self):
        price = {"provider": "p", "model": "m", "input": 1, "output": 1, "source_url": "u", "retrieved": "2026-10-18", "valid_until": "2026-12-31"}
        pricing.check_valid(price, datetime.date(2026, 12, 31))
        with self.assertRaises(pricing.PricingError): pricing.check_valid(price, datetime.date(2027, 1, 1))
        pricing.check_valid({k: v for k, v in price.items() if k != "valid_until"}, datetime.date(2030, 1, 1))
        d = tempfile.mkdtemp(); p = os.path.join(d, "pricing.json")
        with open(p, "w") as f: json.dump({"currency": "USD", "models": [dict(price, valid_until="31/12/2026")]}, f)
        with self.assertRaises(pricing.PricingError): pricing.load_pricing(p)
        shipped = pricing.load_pricing(pricing.default_pricing_path())
        self.assertTrue(all("valid_until" in e for e in shipped["entries"].values()))


if __name__ == "__main__":
    unittest.main()
