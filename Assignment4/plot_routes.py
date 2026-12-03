"""Generate offline route plots for ORIGINAL, B2 and B3."""

from pathlib import Path
import matplotlib.pyplot as plt

from planner import prescribed_map, apply_obstacle, astar, route_cost


def main():
    out = Path("assets"); out.mkdir(parents=True, exist_ok=True)
    start, goal = (14, 1), (14, 14)
    original = prescribed_map()
    for scenario in ("ORIGINAL", "B2", "B3"):
        grid = original if scenario == "ORIGINAL" else apply_obstacle(original, scenario)
        found, path, reason = astar(grid, start, goal)
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.imshow(grid, cmap="gray_r", origin="upper", vmin=0, vmax=1)
        if found:
            ax.plot([c for r, c in path], [r for r, c in path], "b-o", linewidth=2, label=f"A* {route_cost(path)} moves")
        ax.scatter([start[1]], [start[0]], marker="s", s=100, color="red", label="S")
        ax.scatter([goal[1]], [goal[0]], marker="s", s=100, color="green", label="G")
        ax.set_xticks(range(16)); ax.set_yticks(range(16)); ax.grid(alpha=0.25)
        ax.set_title(f"{scenario} - {reason}"); ax.legend()
        fig.tight_layout(); fig.savefig(out / f"{scenario.lower()}_route.png", dpi=150)
        plt.close(fig)


if __name__ == "__main__":
    main()
