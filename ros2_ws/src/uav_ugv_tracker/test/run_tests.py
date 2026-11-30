"""Dependency-free runner for the mission tests."""
import test_mission

def main():
    tests = sorted(name for name in vars(test_mission) if name.startswith("test_"))
    for name in tests:
        getattr(test_mission, name)()
        print(f"PASS {name}")
    print(f"{len(tests)} tests passed")

if __name__ == "__main__":
    main()
