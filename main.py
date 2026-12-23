"""Keep the original project-level simulation command available."""

from control_algorithm.common.environment import CONTROL, ENVIRONMENTS, make_env
from data_collection.runner import main, run

if __name__ == "__main__":
    main()
