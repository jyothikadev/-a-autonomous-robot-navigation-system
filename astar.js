/**
 * A* Search Algorithm for grid-based pathfinding.
 *
 * Exports:
 *   astarSearch(grid, start, goal, rows, cols)
 *     → { path: [[r,c], ...], explored: [[r,c], ...] }  or  null  if no path
 *
 * `grid` is a flat Uint8Array where 0 = free, 1 = obstacle.
 * Movement is 4-directional (up, down, left, right).
 */

const AStar = (() => {

  /* ---- Min-heap (binary) keyed on f = g + h ---- */

  class MinHeap {
    constructor() { this._data = []; }

    get size() { return this._data.length; }

    push(node) {
      this._data.push(node);
      this._bubbleUp(this._data.length - 1);
    }

    pop() {
      const top = this._data[0];
      const last = this._data.pop();
      if (this._data.length > 0) {
        this._data[0] = last;
        this._sinkDown(0);
      }
      return top;
    }

    _bubbleUp(i) {
      const d = this._data;
      while (i > 0) {
        const parent = (i - 1) >> 1;
        if (d[i].f < d[parent].f) {
          [d[i], d[parent]] = [d[parent], d[i]];
          i = parent;
        } else break;
      }
    }

    _sinkDown(i) {
      const d = this._data;
      const len = d.length;
      while (true) {
        let smallest = i;
        const l = 2 * i + 1;
        const r = 2 * i + 2;
        if (l < len && d[l].f < d[smallest].f) smallest = l;
        if (r < len && d[r].f < d[smallest].f) smallest = r;
        if (smallest !== i) {
          [d[i], d[smallest]] = [d[smallest], d[i]];
          i = smallest;
        } else break;
      }
    }
  }

  /* ---- Heuristic: Manhattan distance ---- */
  function heuristic(r1, c1, r2, c2) {
    return Math.abs(r1 - r2) + Math.abs(c1 - c2);
  }

  /* ---- Flat index helper ---- */
  function idx(r, c, cols) { return r * cols + c; }

  /* ---- Directions: up, down, left, right ---- */
  const DR = [-1, 1, 0, 0];
  const DC = [0, 0, -1, 1];

  /**
   * Runs A* from `start` to `goal` on the given grid.
   *
   * @param {Uint8Array} grid   – flat grid (0=free, 1=obstacle)
   * @param {[number,number]} start – [row, col]
   * @param {[number,number]} goal  – [row, col]
   * @param {number} rows
   * @param {number} cols
   * @returns {{ path: number[][], explored: number[][] } | null}
   */
  function search(grid, start, goal, rows, cols) {
    const [sr, sc] = start;
    const [gr, gc] = goal;
    const total = rows * cols;

    const gScore = new Float32Array(total).fill(Infinity);
    const fScore = new Float32Array(total).fill(Infinity);
    const cameFrom = new Int32Array(total).fill(-1);
    const closed = new Uint8Array(total);

    const explored = [];

    const startIdx = idx(sr, sc, cols);
    gScore[startIdx] = 0;
    fScore[startIdx] = heuristic(sr, sc, gr, gc);

    const open = new MinHeap();
    open.push({ r: sr, c: sc, f: fScore[startIdx] });

    while (open.size > 0) {
      const { r, c } = open.pop();
      const ci = idx(r, c, cols);

      if (closed[ci]) continue;
      closed[ci] = 1;
      explored.push([r, c]);

      // Goal reached
      if (r === gr && c === gc) {
        return { path: reconstructPath(cameFrom, ci, cols), explored };
      }

      for (let d = 0; d < 4; d++) {
        const nr = r + DR[d];
        const nc = c + DC[d];
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
        const ni = idx(nr, nc, cols);
        if (closed[ni] || grid[ni] === 1) continue;

        const tentG = gScore[ci] + 1;
        if (tentG < gScore[ni]) {
          gScore[ni] = tentG;
          fScore[ni] = tentG + heuristic(nr, nc, gr, gc);
          cameFrom[ni] = ci;
          open.push({ r: nr, c: nc, f: fScore[ni] });
        }
      }
    }

    // No path found
    return null;
  }

  function reconstructPath(cameFrom, goalIdx, cols) {
    const path = [];
    let cur = goalIdx;
    while (cur !== -1) {
      const r = Math.floor(cur / cols);
      const c = cur % cols;
      path.push([r, c]);
      cur = cameFrom[cur];
    }
    path.reverse();
    return path;
  }

  return { search };
})();
