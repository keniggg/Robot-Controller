"""The admission boundary distributed in this waiting snapshot has no execution backend."""
import json
import sys

def main():
    print(json.dumps({"request_id":"06K-ba3d6e-build-01", "decision":"DENY",
                      "reason":"SEALED_WAITING_FOR_INDEPENDENT_APPROVAL",
                      "effective_build_budget":0,"effective_temporary_steps":0,
                      "dispatch":False}))
    return 77
if __name__ == "__main__":
    sys.exit(main())
