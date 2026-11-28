/**
 * app.js – Robot Navigation Controller
 *
 * Manages the simulation loop, canvas rendering, and UI interactions.
 * The robot uses A* search over its *knowledge map* (what it has discovered so far)
 * and updates the knowledge base whenever it detects new obstacles within its
 * vision range.  If the planned path is blocked, the robot replans automatically.
 */

(() => {
  'use strict';

  /* ===================================================================
   *  Constants & Colour definitions
   * =================================================================== */

  const CELL = {
    EMPTY:    0,
    OBSTACLE: 1,
  };

  const KNOWLEDGE = {
    UNKNOWN: 0,
    FREE:    1,
    BLOCKED: 2,
  };

  const COLOURS = {
    empty:     '#f5f6f8',
    obstacle:  '#2e3340',
    hidden:    '#d9534f',
    robot:     '#1a8fc4',
    goal:      '#34a85a',
    path:      '#8ac4e8',
    explored:  '#cfe0ed',
    visible:   '#faeab8',
    unknown:   '#c9cad0',
    trail:     '#a78bca',
    gridLine:  '#e1e3e8',
  };

  /* ===================================================================
   *  DOM refs
   * =================================================================== */

  const $ = (id) => document.getElementById(id);
  const actualCanvas    = $('actual-map-canvas');
  const knowledgeCanvas = $('knowledge-map-canvas');
  const actualCtx       = actualCanvas.getContext('2d');
  const knowledgeCtx    = knowledgeCanvas.getContext('2d');

  const elGridSize     = $('grid-size');
  const elDensity      = $('obstacle-density');
  const elVisionRange  = $('vision-range');
  const elSpeed        = $('speed');
  const btnGenerate    = $('btn-generate');
  const btnSelectStart = $('btn-select-start');
  const btnSelectGoal  = $('btn-select-goal');
  const btnStart       = $('btn-start');
  const btnPause       = $('btn-pause');
  const btnReset       = $('btn-reset');
  const elSteps        = $('steps-count');
  const elReplans      = $('replans-count');
  const elStatus       = $('status-text');
  const elLogScroll    = $('log-scroll');

  /* ===================================================================
   *  State
   * =================================================================== */

  let rows = 15, cols = 15;
  let density = 0.2;
  let visionRange = 2;
  let speed = 200;

  let actualGrid    = null;   // Uint8Array  (ground truth)
  let knowledgeGrid = null;   // Uint8Array  (robot's knowledge)

  let robotPos  = [0, 0];
  let goalPos   = [0, 0];
  let path      = [];         // current planned path
  let pathIndex = 0;
  let explored  = [];         // A* explored nodes (for visualisation)
  let trail     = [];         // cells the robot has visited
  let visibleCells = new Set();

  let steps   = 0;
  let replans = 0;
  let running = false;
  let paused  = false;
  let timer   = null;
  let finished = false;
  let originalStart = [0, 0];
  let originalGoal  = [0, 0];
  let placementMode = 'none'; // 'none' | 'start' | 'goal'

  /* ===================================================================
   *  Logging
   * =================================================================== */

  let logCount = 0;

  function log(msg, cls = '') {
    logCount++;
    const ts = String(logCount).padStart(3, '0');
    const el = document.createElement('div');
    el.className = 'log-entry' + (cls ? ' ' + cls : '');
    el.innerHTML = `<span class="log-time">[${ts}]</span> ${msg}`;
    // Remove placeholder
    const empty = elLogScroll.querySelector('.log-empty');
    if (empty) empty.remove();
    elLogScroll.appendChild(el);
    elLogScroll.scrollTop = elLogScroll.scrollHeight;
  }

  function clearLog() {
    logCount = 0;
    elLogScroll.innerHTML = '<p class="log-empty">Generate a map to begin.</p>';
  }

  /* ===================================================================
   *  Grid helpers
   * =================================================================== */

  function idx(r, c) { return r * cols + c; }

  function generateMap() {
    rows = cols = Math.max(5, Math.min(50, parseInt(elGridSize.value, 10) || 15));
    density = parseFloat(elDensity.value);
    visionRange = parseInt(elVisionRange.value, 10);

    const total = rows * cols;
    actualGrid    = new Uint8Array(total);
    knowledgeGrid = new Uint8Array(total);   // 0 = unknown

    // Random obstacles
    for (let i = 0; i < total; i++) {
      actualGrid[i] = (Math.random() < density) ? CELL.OBSTACLE : CELL.EMPTY;
    }

    // Pick start and goal that are not obstacles and far apart
    const pickFree = () => {
      let r, c;
      do { r = Math.floor(Math.random() * rows); c = Math.floor(Math.random() * cols); }
      while (actualGrid[idx(r, c)] === CELL.OBSTACLE);
      return [r, c];
    };

    // Place start in top-left quadrant, goal in bottom-right
    let attempts = 0;
    do {
      robotPos = pickFreeInRegion(0, 0, Math.floor(rows / 2), Math.floor(cols / 2));
      goalPos  = pickFreeInRegion(Math.ceil(rows / 2), Math.ceil(cols / 2), rows - 1, cols - 1);
      attempts++;
    } while (
      (Math.abs(robotPos[0] - goalPos[0]) + Math.abs(robotPos[1] - goalPos[1])) < Math.floor(rows * 0.6)
      && attempts < 100
    );

    // Ensure start & goal are free
    actualGrid[idx(robotPos[0], robotPos[1])] = CELL.EMPTY;
    actualGrid[idx(goalPos[0],  goalPos[1])]  = CELL.EMPTY;

    // Reset state
    path = [];
    pathIndex = 0;
    explored = [];
    trail = [];
    visibleCells = new Set();
    steps = 0;
    replans = 0;
    running = false;
    paused = false;
    finished = false;
    clearTimer();
    updateStats();
    clearLog();

    // Initial scan from start position
    scanSurroundings();

    log(`Map generated: ${rows}×${cols}, density ${(density * 100).toFixed(0)}%`);
    log(`Robot at (${robotPos[0]},${robotPos[1]})  →  Goal at (${goalPos[0]},${goalPos[1]})`);

    // Save originals for reset
    originalStart = [...robotPos];
    originalGoal  = [...goalPos];

    btnStart.disabled = false;
    btnPause.disabled = true;
    btnReset.disabled = false;
    btnSelectStart.disabled = false;
    btnSelectGoal.disabled = false;
    setPlacementMode('none');

    render();
  }

  function pickFreeInRegion(r0, c0, r1, c1) {
    let r, c;
    let attempts = 0;
    do {
      r = r0 + Math.floor(Math.random() * (r1 - r0 + 1));
      c = c0 + Math.floor(Math.random() * (c1 - c0 + 1));
      attempts++;
      if (attempts > 200) break;
    } while (actualGrid[idx(r, c)] === CELL.OBSTACLE);
    return [r, c];
  }

  /* ===================================================================
   *  Robot perception – scan surroundings
   * =================================================================== */

  function scanSurroundings() {
    const [rr, rc] = robotPos;
    visibleCells = new Set();
    let newObstaclesFound = false;

    for (let dr = -visionRange; dr <= visionRange; dr++) {
      for (let dc = -visionRange; dc <= visionRange; dc++) {
        const nr = rr + dr;
        const nc = rc + dc;
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
        // Manhattan-distance vision
        if (Math.abs(dr) + Math.abs(dc) > visionRange) continue;

        const i = idx(nr, nc);
        visibleCells.add(i);

        const prev = knowledgeGrid[i];
        if (actualGrid[i] === CELL.OBSTACLE) {
          if (prev !== KNOWLEDGE.BLOCKED) {
            knowledgeGrid[i] = KNOWLEDGE.BLOCKED;
            newObstaclesFound = true;
          }
        } else {
          if (prev !== KNOWLEDGE.FREE) {
            knowledgeGrid[i] = KNOWLEDGE.FREE;
          }
        }
      }
    }

    return newObstaclesFound;
  }

  /* ===================================================================
   *  Build the grid A* sees – from robot's knowledge
   * =================================================================== */

  function buildKnowledgeGridForAStar() {
    const total = rows * cols;
    const g = new Uint8Array(total);
    for (let i = 0; i < total; i++) {
      // Treat unknown cells as free (optimistic planning)
      g[i] = (knowledgeGrid[i] === KNOWLEDGE.BLOCKED) ? 1 : 0;
    }
    return g;
  }

  /* ===================================================================
   *  Planning
   * =================================================================== */

  function planPath() {
    const g = buildKnowledgeGridForAStar();
    const result = AStar.search(g, robotPos, goalPos, rows, cols);
    if (result) {
      path = result.path;
      pathIndex = 0;
      explored = result.explored;
      return true;
    }
    path = [];
    pathIndex = 0;
    explored = [];
    return false;
  }

  /* ===================================================================
   *  Simulation step
   * =================================================================== */

  function step() {
    if (!running || paused || finished) return;

    // 1. Scan surroundings and check for new obstacles
    const foundNew = scanSurroundings();

    // 2. If new obstacles detected, check if current path is still valid
    if (foundNew || path.length === 0) {
      // Check if current path passes through a now-known obstacle
      let needReplan = path.length === 0;
      if (!needReplan) {
        for (let i = pathIndex; i < path.length; i++) {
          const [pr, pc] = path[i];
          if (knowledgeGrid[idx(pr, pc)] === KNOWLEDGE.BLOCKED) {
            needReplan = true;
            break;
          }
        }
      }

      if (needReplan) {
        replans++;
        log(`⚠ Obstacle detected! Replanning (replan #${replans})...`, 'log-replan');
        const ok = planPath();
        if (!ok) {
          log('✗ No path to goal — blocked!', 'log-fail');
          elStatus.textContent = 'Blocked';
          running = false;
          clearTimer();
          updateStats();
          render();
          return;
        }
        log(`New path found (${path.length - 1} steps)`);
      }
    }

    // Initial plan if no path yet
    if (path.length === 0) {
      const ok = planPath();
      if (!ok) {
        log('✗ No path to goal!', 'log-fail');
        elStatus.textContent = 'Blocked';
        running = false;
        clearTimer();
        updateStats();
        render();
        return;
      }
      log(`Initial path: ${path.length - 1} steps`);
    }

    // 3. Move along the path
    pathIndex++;
    if (pathIndex < path.length) {
      const next = path[pathIndex];
      // Double-check next cell isn't actually blocked (in the real world)
      if (actualGrid[idx(next[0], next[1])] === CELL.OBSTACLE) {
        // Shouldn't happen if scan worked, but safety net
        knowledgeGrid[idx(next[0], next[1])] = KNOWLEDGE.BLOCKED;
        replans++;
        log(`⚠ Path cell blocked at (${next[0]},${next[1]})! Replanning...`, 'log-replan');
        const ok = planPath();
        if (!ok) {
          log('✗ No path to goal — blocked!', 'log-fail');
          elStatus.textContent = 'Blocked';
          running = false;
          clearTimer();
          updateStats();
          render();
          return;
        }
        log(`New path found (${path.length - 1} steps)`);
        // Don't move this tick – will move next tick
      } else {
        trail.push([...robotPos]);
        robotPos = [next[0], next[1]];
        steps++;
      }
    }

    // 4. Check if goal reached
    if (robotPos[0] === goalPos[0] && robotPos[1] === goalPos[1]) {
      trail.push([...robotPos]);
      finished = true;
      running = false;
      clearTimer();
      log(`✓ Goal reached in ${steps} steps with ${replans} replan(s)!`, 'log-success');
      elStatus.textContent = 'Done!';
      updateStats();
      // Final scan so the knowledge map shows the goal area
      scanSurroundings();
      render();
      return;
    }

    // Re-scan after moving (new position reveals new cells)
    const foundAfterMove = scanSurroundings();
    if (foundAfterMove) {
      // Check path validity again
      for (let i = pathIndex; i < path.length; i++) {
        const [pr, pc] = path[i];
        if (knowledgeGrid[idx(pr, pc)] === KNOWLEDGE.BLOCKED) {
          replans++;
          log(`⚠ Obstacle ahead at (${pr},${pc})! Replanning...`, 'log-replan');
          const ok = planPath();
          if (!ok) {
            log('✗ No path to goal — blocked!', 'log-fail');
            elStatus.textContent = 'Blocked';
            running = false;
            clearTimer();
            updateStats();
            render();
            return;
          }
          log(`New path found (${path.length - 1} steps)`);
          break;
        }
      }
    }

    updateStats();
    render();

    // Schedule next step
    timer = setTimeout(step, speed);
  }

  function clearTimer() {
    if (timer) { clearTimeout(timer); timer = null; }
  }

  /* ===================================================================
   *  Rendering
   * =================================================================== */

  function render() {
    renderGrid(actualCtx, actualCanvas, 'actual');
    renderGrid(knowledgeCtx, knowledgeCanvas, 'knowledge');
  }

  function renderGrid(ctx, canvas, mode) {
    const wrapper = canvas.parentElement;
    const size = Math.floor(wrapper.clientWidth * (window.devicePixelRatio || 1));
    canvas.width = size;
    canvas.height = size;

    const cellSize = size / cols;
    const total = rows * cols;

    ctx.clearRect(0, 0, size, size);

    // Build sets for fast lookup
    const pathSet = new Set();
    if (path.length > 0) {
      for (let i = pathIndex; i < path.length; i++) {
        pathSet.add(idx(path[i][0], path[i][1]));
      }
    }
    const exploredSet = new Set(explored.map(([r, c]) => idx(r, c)));
    const trailSet = new Set(trail.map(([r, c]) => idx(r, c)));
    const robotIdx = idx(robotPos[0], robotPos[1]);
    const goalIdx = idx(goalPos[0], goalPos[1]);

    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        const i = idx(r, c);
        const x = c * cellSize;
        const y = r * cellSize;

        let colour;

        if (mode === 'actual') {
          // ---------- Actual Map ----------
          if (i === robotIdx) {
            colour = COLOURS.robot;
          } else if (i === goalIdx) {
            colour = COLOURS.goal;
          } else if (actualGrid[i] === CELL.OBSTACLE) {
            // Show hidden obstacles (ones robot doesn't know about) differently
            if (knowledgeGrid[i] === KNOWLEDGE.BLOCKED) {
              colour = COLOURS.obstacle;
            } else {
              colour = COLOURS.hidden;
            }
          } else if (trailSet.has(i)) {
            colour = COLOURS.trail;
          } else if (pathSet.has(i)) {
            colour = COLOURS.path;
          } else if (exploredSet.has(i)) {
            colour = COLOURS.explored;
          } else {
            colour = COLOURS.empty;
          }
        } else {
          // ---------- Knowledge Map ----------
          if (i === robotIdx) {
            colour = COLOURS.robot;
          } else if (i === goalIdx) {
            colour = COLOURS.goal;
          } else if (knowledgeGrid[i] === KNOWLEDGE.UNKNOWN) {
            colour = COLOURS.unknown;
          } else if (knowledgeGrid[i] === KNOWLEDGE.BLOCKED) {
            colour = COLOURS.obstacle;
          } else if (trailSet.has(i)) {
            colour = COLOURS.trail;
          } else if (pathSet.has(i)) {
            colour = COLOURS.path;
          } else if (visibleCells.has(i)) {
            colour = COLOURS.visible;
          } else if (exploredSet.has(i)) {
            colour = COLOURS.explored;
          } else {
            colour = COLOURS.empty;
          }
        }

        // Draw cell
        ctx.fillStyle = colour;
        const gap = Math.max(1, cellSize * 0.06);
        const rounded = Math.max(1, cellSize * 0.12);
        roundRect(ctx, x + gap / 2, y + gap / 2, cellSize - gap, cellSize - gap, rounded);
        ctx.fill();
      }
    }

    // Draw robot icon
    drawRobotIcon(ctx, robotPos[1] * cellSize, robotPos[0] * cellSize, cellSize);

    // Draw goal icon
    drawGoalIcon(ctx, goalPos[1] * cellSize, goalPos[0] * cellSize, cellSize);
  }

  function roundRect(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.lineTo(x + w - r, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + r);
    ctx.lineTo(x + w, y + h - r);
    ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
    ctx.lineTo(x + r, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - r);
    ctx.lineTo(x, y + r);
    ctx.quadraticCurveTo(x, y, x + r, y);
    ctx.closePath();
  }

  function drawRobotIcon(ctx, x, y, size) {
    const cx = x + size / 2;
    const cy = y + size / 2;
    const r = size * 0.28;

    // Body
    ctx.fillStyle = '#fff';
    ctx.globalAlpha = 0.92;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fill();

    // Eyes
    ctx.globalAlpha = 1;
    ctx.fillStyle = COLOURS.robot;
    const eyeR = r * 0.22;
    const eyeOff = r * 0.32;
    ctx.beginPath();
    ctx.arc(cx - eyeOff, cy - r * 0.12, eyeR, 0, Math.PI * 2);
    ctx.fill();
    ctx.beginPath();
    ctx.arc(cx + eyeOff, cy - r * 0.12, eyeR, 0, Math.PI * 2);
    ctx.fill();

    // Mouth
    ctx.strokeStyle = COLOURS.robot;
    ctx.lineWidth = Math.max(1, size * 0.03);
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.arc(cx, cy + r * 0.1, r * 0.35, 0.15 * Math.PI, 0.85 * Math.PI);
    ctx.stroke();
  }

  function drawGoalIcon(ctx, x, y, size) {
    const cx = x + size / 2;
    const cy = y + size / 2;
    const s = size * 0.25;

    ctx.fillStyle = '#fff';
    ctx.globalAlpha = 0.92;

    // Star
    ctx.beginPath();
    for (let i = 0; i < 5; i++) {
      const angle = (i * 4 * Math.PI) / 5 - Math.PI / 2;
      const px = cx + s * Math.cos(angle);
      const py = cy + s * Math.sin(angle);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.closePath();
    ctx.fill();
    ctx.globalAlpha = 1;
  }

  /* ===================================================================
   *  Stats & UI
   * =================================================================== */

  function updateStats() {
    elSteps.textContent = steps;
    elReplans.textContent = replans;
  }

  /* ===================================================================
   *  Event handlers
   * =================================================================== */

  btnGenerate.addEventListener('click', () => {
    speed = parseInt(elSpeed.value, 10);
    generateMap();
    elStatus.textContent = 'Ready';
  });

  btnStart.addEventListener('click', () => {
    if (finished) return;
    speed = parseInt(elSpeed.value, 10);

    if (!running) {
      running = true;
      paused = false;
      elStatus.textContent = 'Navigating';
      btnStart.disabled = true;
      btnPause.disabled = false;

      // Do initial plan
      if (path.length === 0) {
        const ok = planPath();
        if (!ok) {
          log('✗ No initial path found!', 'log-fail');
          elStatus.textContent = 'Blocked';
          running = false;
          btnStart.disabled = false;
          btnPause.disabled = true;
          render();
          return;
        }
        log(`Initial path planned: ${path.length - 1} steps`);
        render();
      }

      timer = setTimeout(step, speed);
    }
  });

  btnPause.addEventListener('click', () => {
    if (finished) return;
    if (running && !paused) {
      paused = true;
      clearTimer();
      elStatus.textContent = 'Paused';
      btnPause.textContent = '▶ Resume';
      btnPause.innerHTML = `
        <svg width="16" height="16" viewBox="0 0 16 16" fill="none"><polygon points="4,2 14,8 4,14" fill="currentColor"/></svg>
        Resume`;
    } else if (running && paused) {
      paused = false;
      elStatus.textContent = 'Navigating';
      btnPause.innerHTML = `
        <svg width="16" height="16" viewBox="0 0 16 16" fill="none"><rect x="3" y="2" width="4" height="12" rx="1" fill="currentColor"/><rect x="9" y="2" width="4" height="12" rx="1" fill="currentColor"/></svg>
        Pause`;
      timer = setTimeout(step, speed);
    }
  });

  btnReset.addEventListener('click', () => {
    clearTimer();
    running = false;
    paused = false;
    finished = false;

    // Reset robot to start position – re-use same map
    if (actualGrid) {
      // re-pick start/goal is already stored
      // Reset knowledge & trail
      knowledgeGrid = new Uint8Array(rows * cols);
      path = [];
      pathIndex = 0;
      explored = [];
      trail = [];
      visibleCells = new Set();
      steps = 0;
      replans = 0;

      // Find original start (top-left free cell)
      // Actually robotPos is already set from generate. Let's store originals.
      robotPos = [...originalStart];
      goalPos  = [...originalGoal];

      scanSurroundings();
      updateStats();
      elStatus.textContent = 'Ready';
      btnStart.disabled = false;
      btnPause.disabled = true;
      btnPause.innerHTML = `
        <svg width="16" height="16" viewBox="0 0 16 16" fill="none"><rect x="3" y="2" width="4" height="12" rx="1" fill="currentColor"/><rect x="9" y="2" width="4" height="12" rx="1" fill="currentColor"/></svg>
        Pause`;
      clearLog();
      log('Map reset. Ready to navigate.');
      render();
    }
  });


  // Speed change while running
  elSpeed.addEventListener('change', () => {
    speed = parseInt(elSpeed.value, 10);
  });

  /* ===================================================================
   *  Placement mode – Select Start / Select Goal
   * =================================================================== */

  function setPlacementMode(mode) {
    placementMode = mode;
    btnSelectStart.classList.toggle('active', mode === 'start');
    btnSelectGoal.classList.toggle('active', mode === 'goal');
    actualCanvas.classList.toggle('placement-cursor', mode !== 'none');
  }

  btnSelectStart.addEventListener('click', () => {
    if (running) return;
    setPlacementMode(placementMode === 'start' ? 'none' : 'start');
  });

  btnSelectGoal.addEventListener('click', () => {
    if (running) return;
    setPlacementMode(placementMode === 'goal' ? 'none' : 'goal');
  });

  actualCanvas.addEventListener('click', (e) => {
    if (placementMode === 'none' || !actualGrid || running) return;

    // Convert pixel coords to grid cell
    const rect = actualCanvas.getBoundingClientRect();
    const scaleX = actualCanvas.width / rect.width;
    const scaleY = actualCanvas.height / rect.height;
    const px = (e.clientX - rect.left) * scaleX;
    const py = (e.clientY - rect.top) * scaleY;
    const cellSize = actualCanvas.width / cols;
    const c = Math.floor(px / cellSize);
    const r = Math.floor(py / cellSize);

    if (r < 0 || r >= rows || c < 0 || c >= cols) return;

    // Don't place on an obstacle
    if (actualGrid[idx(r, c)] === CELL.OBSTACLE) {
      log(`⚠ Cannot place on an obstacle at (${r},${c})`, 'log-replan');
      return;
    }

    if (placementMode === 'start') {
      // Don't place on top of the goal
      if (r === goalPos[0] && c === goalPos[1]) {
        log('⚠ Start cannot be the same as goal', 'log-replan');
        return;
      }
      robotPos = [r, c];
      originalStart = [r, c];
      // Reset knowledge for new start position
      knowledgeGrid = new Uint8Array(rows * cols);
      path = [];
      pathIndex = 0;
      explored = [];
      trail = [];
      visibleCells = new Set();
      scanSurroundings();
      log(`Start set to (${r},${c})`);
    } else if (placementMode === 'goal') {
      // Don't place on top of the robot
      if (r === robotPos[0] && c === robotPos[1]) {
        log('⚠ Goal cannot be the same as start', 'log-replan');
        return;
      }
      goalPos = [r, c];
      originalGoal = [r, c];
      path = [];
      pathIndex = 0;
      explored = [];
      log(`Goal set to (${r},${c})`);
    }

    setPlacementMode('none');
    render();
  });

  /* ===================================================================
   *  Resize handling
   * =================================================================== */

  let resizeTimer;
  window.addEventListener('resize', () => {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(() => { if (actualGrid) render(); }, 100);
  });

  /* ===================================================================
   *  Initial render
   * =================================================================== */

  // Draw empty canvases on load
  function renderEmpty(ctx, canvas) {
    const wrapper = canvas.parentElement;
    const size = Math.floor(wrapper.clientWidth * (window.devicePixelRatio || 1));
    canvas.width = size;
    canvas.height = size;
    ctx.fillStyle = COLOURS.empty;
    ctx.fillRect(0, 0, size, size);
    ctx.fillStyle = '#bbb';
    ctx.font = `${size * 0.04}px Inter, sans-serif`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('Click "Generate Map" to start', size / 2, size / 2);
  }

  renderEmpty(actualCtx, actualCanvas);
  renderEmpty(knowledgeCtx, knowledgeCanvas);

})();
