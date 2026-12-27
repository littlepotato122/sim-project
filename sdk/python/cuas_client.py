#!/usr/bin/env python3
"""
Zero-dependency Python SDK & CLI demo for calling the CUAS simulation server
headlessly (without opening any browser frontend).
"""
import json
import sys
import urllib.error
import urllib.request


class CuasClient:
    def __init__(self, base_url: str = "http://127.0.0.1:8080"):
        self.base_url = base_url.rstrip("/")

    def _req(self, method: str, path: str, body=None):
        data = None if body is None else json.dumps(body).encode("utf-8")
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(f"{self.base_url}{path}", data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=60) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            raise RuntimeError(f"HTTP {e.code} {path}: {e.read().decode('utf-8', 'ignore')}") from e

    def health(self):
        return self._req("GET", "/api/v1/health")

    def list_catalog(self, category=None):
        q = f"?category={category}" if category else ""
        return self._req("GET", f"/api/v1/catalog{q}")

    def clone_model(self, src_id: str, new_id: str, new_name: str):
        return self._req("POST", f"/api/v1/catalog/{src_id}/clone", {"new_id": new_id, "new_name": new_name})

    def update_model(self, model_id: str, item: dict):
        return self._req("PUT", f"/api/v1/catalog/{model_id}", item)

    def delete_model(self, model_id: str):
        return self._req("DELETE", f"/api/v1/catalog/{model_id}")

    def simulate(self, scenario_id: str, seed: int = 42, overrides=None, include_czml: bool = False):
        return self._req("POST", "/api/v1/headless/simulate", {
            "scenario_id": scenario_id,
            "seed": seed,
            "overrides": overrides or {},
            "include_czml": include_czml,
        })

    def monte_carlo(self, scenario_id: str, num_trials: int = 60, num_threads: int = 4,
                    master_seed: int = 2026, perturbations=None, overrides=None):
        return self._req("POST", "/api/v1/headless/monte-carlo", {
            "scenario_id": scenario_id,
            "num_trials": num_trials,
            "num_threads": num_threads,
            "master_seed": master_seed,
            "perturbations": perturbations or {},
            "overrides": overrides or {},
            "async": False,
        })


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8080"
    client = CuasClient(url)
    print("1. Health:", json.dumps(client.health(), ensure_ascii=False))

    custom_id = "sdk_demo_missile"
    try:
        client.delete_model(custom_id)
    except Exception:
        pass
    cloned = client.clone_model("missile_cuas_micro", custom_id, "SDK自定义高机动导弹")
    cloned["params"]["max_lateral_g"] = 32.0
    cloned["params"]["fuze_radius_m"] = 6.0
    client.update_model(custom_id, cloned)
    print(f"2. Created & tuned custom model: {custom_id}")

    single = client.simulate("mountain_convoy_missile", seed=42)
    print("3. Single headless trial:", json.dumps({
        "detected": single["detected"],
        "damage_level": single["damage_level"],
        "miss_distance_m": single["miss_distance_m"],
        "kill_time_s": single["kill_time_s"],
        "killed_component": single["killed_component"],
    }, ensure_ascii=False))

    mc = client.monte_carlo(
        "mountain_convoy_missile",
        num_trials=40,
        num_threads=4,
        master_seed=1001,
        perturbations={"azimuth_spread_deg": 20.0, "wind_speed_max_mps": 5.0},
    )
    print("4. Headless Monte Carlo:", json.dumps({
        "run_id": mc["run_id"],
        "total_trials": mc["total_trials"],
        "elapsed_ms": round(mc["elapsed_ms"], 1),
        "pd": mc["pd"],
        "pk_mission": mc["pk_mission"],
        "pk_hard": mc["pk_hard"],
    }, ensure_ascii=False))

    client.delete_model(custom_id)
    print("5. Cleaned up custom demo model.")


if __name__ == "__main__":
    main()
