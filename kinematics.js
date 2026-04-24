// Kinematics Engine
class KinematicsEngine {
    constructor() {
        this.dof = 3;
        this.joints = [];
        this.currentMode = 'forward';
        this.endEffectorPos = { x: 0, y: 0, z: 0 };
        this.calculationSteps = [];
        this.loadSession();
    }

    clampDof(dof) {
        return Math.max(1, Math.min(10, Number.isFinite(dof) ? dof : 3));
    }

    getAxisForJoint(index) {
        const axisPattern = ['z', 'y', 'z', 'y', 'z', 'x', 'y', 'z', 'x', 'y'];
        return axisPattern[index % axisPattern.length];
    }

    createDefaultJoint(index, existingJoint = {}) {
        return {
            id: index,
            length: Number.isFinite(existingJoint.length) ? existingJoint.length : 100,
            angle: Number.isFinite(existingJoint.angle) ? existingJoint.angle : 0,
            minAngle: Number.isFinite(existingJoint.minAngle) ? existingJoint.minAngle : -180,
            maxAngle: Number.isFinite(existingJoint.maxAngle) ? existingJoint.maxAngle : 180,
            axis: existingJoint.axis || this.getAxisForJoint(index)
        };
    }

    initializeJoints(dof) {
        const clampedDof = this.clampDof(dof);
        const existingJoints = Array.isArray(this.joints) ? this.joints : [];

        this.dof = clampedDof;
        this.joints = [];

        for (let i = 0; i < clampedDof; i++) {
            this.joints.push(this.createDefaultJoint(i, existingJoints[i]));
        }
    }

    getAxisVector(axis) {
        if (axis === 'x') return { x: 1, y: 0, z: 0 };
        if (axis === 'y') return { x: 0, y: 1, z: 0 };
        return { x: 0, y: 0, z: 1 };
    }

    identityMatrix() {
        return [
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1]
        ];
    }

    rotationMatrix(axis, angleRad) {
        const c = Math.cos(angleRad);
        const s = Math.sin(angleRad);

        if (axis === 'x') {
            return [
                [1, 0, 0],
                [0, c, -s],
                [0, s, c]
            ];
        }

        if (axis === 'y') {
            return [
                [c, 0, s],
                [0, 1, 0],
                [-s, 0, c]
            ];
        }

        return [
            [c, -s, 0],
            [s, c, 0],
            [0, 0, 1]
        ];
    }

    multiplyMatrices(a, b) {
        const result = this.identityMatrix();

        for (let row = 0; row < 3; row++) {
            for (let col = 0; col < 3; col++) {
                result[row][col] = 0;
                for (let i = 0; i < 3; i++) {
                    result[row][col] += a[row][i] * b[i][col];
                }
            }
        }

        return result;
    }

    transformVector(matrix, vector) {
        return {
            x: matrix[0][0] * vector.x + matrix[0][1] * vector.y + matrix[0][2] * vector.z,
            y: matrix[1][0] * vector.x + matrix[1][1] * vector.y + matrix[1][2] * vector.z,
            z: matrix[2][0] * vector.x + matrix[2][1] * vector.y + matrix[2][2] * vector.z
        };
    }

    addVectors(a, b) {
        return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
    }

    subtractVectors(a, b) {
        return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
    }

    scaleVector(vector, scalar) {
        return { x: vector.x * scalar, y: vector.y * scalar, z: vector.z * scalar };
    }

    dotProduct(a, b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    crossProduct(a, b) {
        return {
            x: a.y * b.z - a.z * b.y,
            y: a.z * b.x - a.x * b.z,
            z: a.x * b.y - a.y * b.x
        };
    }

    vectorLength(vector) {
        return Math.sqrt(this.dotProduct(vector, vector));
    }

    normalizeVector(vector) {
        const length = this.vectorLength(vector);
        if (length < 1e-9) {
            return { x: 0, y: 0, z: 0 };
        }

        return this.scaleVector(vector, 1 / length);
    }

    clampAngle(index, angle) {
        const joint = this.joints[index];
        if (!joint) {
            return angle;
        }

        return Math.max(joint.minAngle, Math.min(joint.maxAngle, angle));
    }

    computeChainState(angles) {
        let orientation = this.identityMatrix();
        let currentPos = { x: 0, y: 0, z: 0 };
        const positions = [{ ...currentPos }];
        const worldAxes = [];
        const segments = [];

        for (let i = 0; i < this.joints.length; i++) {
            const joint = this.joints[i];
            const angle = Number.isFinite(angles[i]) ? angles[i] : joint.angle;
            const axis = joint.axis || this.getAxisForJoint(i);
            const axisWorld = this.normalizeVector(
                this.transformVector(orientation, this.getAxisVector(axis))
            );

            worldAxes.push(axisWorld);
            orientation = this.multiplyMatrices(
                orientation,
                this.rotationMatrix(axis, (angle * Math.PI) / 180)
            );

            const linkVector = this.transformVector(orientation, {
                x: joint.length,
                y: 0,
                z: 0
            });
            const nextPos = this.addVectors(currentPos, linkVector);

            segments.push({
                start: { ...currentPos },
                end: { ...nextPos },
                angle,
                axis,
                index: i,
                length: joint.length
            });

            currentPos = nextPos;
            positions.push({ ...currentPos });
        }

        return {
            positions,
            segments,
            worldAxes,
            endEffector: { ...currentPos }
        };
    }

    // Forward Kinematics - Calculate end-effector position from joint angles
    forwardKinematics(angles) {
        const safeAngles = this.joints.map((joint, index) => {
            const angle = Number.isFinite(angles[index]) ? angles[index] : joint.angle;
            return this.clampAngle(index, angle);
        });

        this.calculationSteps = [
            {
                title: 'Initialization',
                description: 'Starting from base (0, 0, 0)',
                formula: 'Position = [0, 0, 0]'
            }
        ];

        const chainState = this.computeChainState(safeAngles);

        chainState.segments.forEach((segment, index) => {
            const dx = segment.end.x - segment.start.x;
            const dy = segment.end.y - segment.start.y;
            const dz = segment.end.z - segment.start.z;

            this.calculationSteps.push({
                title: `Joint ${index + 1} Calculation`,
                description: `Axis: ${segment.axis.toUpperCase()}, Length: ${segment.length}mm, Angle: ${segment.angle.toFixed(2)} deg`,
                formula: `Start = (${segment.start.x.toFixed(2)}, ${segment.start.y.toFixed(2)}, ${segment.start.z.toFixed(2)})\n` +
                    `Delta = (${dx.toFixed(2)}, ${dy.toFixed(2)}, ${dz.toFixed(2)})\n` +
                    `End = (${segment.end.x.toFixed(2)}, ${segment.end.y.toFixed(2)}, ${segment.end.z.toFixed(2)})`
            });
        });

        this.endEffectorPos = chainState.endEffector;
        return {
            position: chainState.endEffector,
            angles: safeAngles
        };
    }

    // Inverse Kinematics - Calculate joint angles from end-effector position
    inverseKinematics(targetX, targetY, targetZ) {
        const target = { x: targetX, y: targetY, z: targetZ };
        const angles = this.joints.map(joint => joint.angle);
        const maxIterations = 80;
        const tolerance = 1;

        this.calculationSteps = [
            {
                title: 'IK Target',
                description: `Target position: (${targetX.toFixed(2)}, ${targetY.toFixed(2)}, ${targetZ.toFixed(2)})`,
                formula: 'Using CCD (Cyclic Coordinate Descent) across all active joints'
            }
        ];

        let chainState = this.computeChainState(angles);

        for (let iteration = 0; iteration < maxIterations; iteration++) {
            const errorVector = this.subtractVectors(target, chainState.endEffector);
            const error = this.vectorLength(errorVector);

            if (error <= tolerance) {
                this.calculationSteps.push({
                    title: `Iteration ${iteration + 1}`,
                    description: 'Target reached within tolerance',
                    formula: `Position error = ${error.toFixed(3)}mm`
                });
                break;
            }

            for (let i = this.joints.length - 1; i >= 0; i--) {
                const jointPos = chainState.positions[i];
                const endPos = chainState.endEffector;
                const axisWorld = chainState.worldAxes[i];
                const jointToEnd = this.subtractVectors(endPos, jointPos);
                const jointToTarget = this.subtractVectors(target, jointPos);

                const endProjected = this.subtractVectors(
                    jointToEnd,
                    this.scaleVector(axisWorld, this.dotProduct(jointToEnd, axisWorld))
                );
                const targetProjected = this.subtractVectors(
                    jointToTarget,
                    this.scaleVector(axisWorld, this.dotProduct(jointToTarget, axisWorld))
                );

                const endLength = this.vectorLength(endProjected);
                const targetLength = this.vectorLength(targetProjected);

                if (endLength < 1e-6 || targetLength < 1e-6) {
                    continue;
                }

                const endDir = this.normalizeVector(endProjected);
                const targetDir = this.normalizeVector(targetProjected);
                const cross = this.crossProduct(endDir, targetDir);
                const dot = Math.max(-1, Math.min(1, this.dotProduct(endDir, targetDir)));
                const signedAngleRad = Math.atan2(this.dotProduct(axisWorld, cross), dot);

                if (Math.abs(signedAngleRad) < 1e-5) {
                    continue;
                }

                angles[i] = this.clampAngle(i, angles[i] + (signedAngleRad * 180) / Math.PI);
                chainState = this.computeChainState(angles);
            }

            if (iteration === maxIterations - 1) {
                const finalError = this.vectorLength(
                    this.subtractVectors(target, chainState.endEffector)
                );
                this.calculationSteps.push({
                    title: `Iteration ${maxIterations}`,
                    description: 'Stopped after max iterations',
                    formula: `Final position error = ${finalError.toFixed(3)}mm`
                });
            }
        }

        chainState.segments.forEach(segment => {
            this.calculationSteps.push({
                title: `Joint ${segment.index + 1} Result`,
                description: `Axis: ${segment.axis.toUpperCase()}, solved angle: ${angles[segment.index].toFixed(2)} deg`,
                formula: `End position after joint ${segment.index + 1}: (${segment.end.x.toFixed(2)}, ${segment.end.y.toFixed(2)}, ${segment.end.z.toFixed(2)})`
            });
        });

        this.endEffectorPos = chainState.endEffector;
        return {
            angles,
            position: chainState.endEffector
        };
    }

    updateJoint(jointIndex, property, value) {
        if (jointIndex < this.joints.length) {
            this.joints[jointIndex][property] = value;
        }
    }

    setMode(mode) {
        this.currentMode = mode;
    }

    getCalculationSteps() {
        return this.calculationSteps;
    }

    saveSession() {
        const sessionData = {
            dof: this.dof,
            joints: this.joints,
            currentMode: this.currentMode,
            endEffectorPos: this.endEffectorPos,
            timestamp: new Date().toISOString()
        };
        localStorage.setItem('kinematicsSession', JSON.stringify(sessionData));
    }

    loadSession() {
        const saved = localStorage.getItem('kinematicsSession');
        if (saved) {
            try {
                const data = JSON.parse(saved);
                this.dof = this.clampDof(data.dof || 3);
                this.joints = Array.isArray(data.joints) ? data.joints : [];
                this.currentMode = data.currentMode || 'forward';
                this.endEffectorPos = data.endEffectorPos || { x: 0, y: 0, z: 0 };
                this.initializeJoints(this.dof);
            } catch (e) {
                console.error('Failed to load session:', e);
                this.initializeJoints(3);
            }
        } else {
            this.initializeJoints(3);
        }
    }

    clearSession() {
        localStorage.removeItem('kinematicsSession');
        this.initializeJoints(3);
    }
}

// UI Controller
class UIController {
    constructor() {
        this.engine = new KinematicsEngine();
        this.setupEventListeners();
        this.renderUI();
    }

    setupEventListeners() {
        document.getElementById('applyDOF').addEventListener('click', () => this.applyDOF());
        document.getElementById('forwardBtn').addEventListener('click', () => this.switchMode('forward'));
        document.getElementById('inverseBtn').addEventListener('click', () => this.switchMode('inverse'));
        document.getElementById('calculateFK').addEventListener('click', () => this.calculateForward());
        document.getElementById('calculateIK').addEventListener('click', () => this.calculateInverse());
        document.getElementById('saveSession').addEventListener('click', () => this.saveSession());
        document.getElementById('loadSession').addEventListener('click', () => this.loadSession());
        document.getElementById('clearSession').addEventListener('click', () => this.clearSession());
    }

    applyDOF() {
        const dof = parseInt(document.getElementById('dofSelect').value, 10);
        this.engine.initializeJoints(dof);
        this.renderUI();
        window.renderer.updateArm(this.engine.joints.map(joint => joint.angle));
        this.engine.saveSession();
    }

    switchMode(mode) {
        this.engine.setMode(mode);

        document.getElementById('forwardBtn').classList.toggle('active', mode === 'forward');
        document.getElementById('inverseBtn').classList.toggle('active', mode === 'inverse');

        document.getElementById('forwardKinSection').style.display = mode === 'forward' ? 'block' : 'none';
        document.getElementById('inverseKinSection').style.display = mode === 'inverse' ? 'block' : 'none';
    }

    renderUI() {
        document.getElementById('dofSelect').value = String(this.engine.dof);
        this.renderJointConfig();
        this.renderAngleSliders();
        this.switchMode(this.engine.currentMode);
    }

    renderJointConfig() {
        const container = document.getElementById('jointsContainer');
        container.innerHTML = '';

        this.engine.joints.forEach((joint, index) => {
            const div = document.createElement('div');
            div.className = 'slider-group';
            div.innerHTML = `
                <label>Joint ${index + 1}</label>
                <div class="form-group">
                    <label>Length (mm):</label>
                    <input type="number" id="jointLength${index}"
                           value="${joint.length}"
                           min="50" max="500" step="10">
                </div>
                <div class="form-group">
                    <label>Min Angle (deg):</label>
                    <input type="number" id="jointMin${index}"
                           value="${joint.minAngle}" step="15">
                </div>
                <div class="form-group">
                    <label>Max Angle (deg):</label>
                    <input type="number" id="jointMax${index}"
                           value="${joint.maxAngle}" step="15">
                </div>
                <div class="form-group">
                    <label>Axis:</label>
                    <input type="text" value="${joint.axis.toUpperCase()}" disabled>
                </div>
            `;
            container.appendChild(div);

            document.getElementById(`jointLength${index}`).addEventListener('change', (e) => {
                this.engine.updateJoint(index, 'length', parseFloat(e.target.value));
                window.renderer.updateArm(this.engine.joints.map(currentJoint => currentJoint.angle));
                this.engine.saveSession();
            });
            document.getElementById(`jointMin${index}`).addEventListener('change', (e) => {
                this.engine.updateJoint(index, 'minAngle', parseFloat(e.target.value));
                this.engine.saveSession();
            });
            document.getElementById(`jointMax${index}`).addEventListener('change', (e) => {
                this.engine.updateJoint(index, 'maxAngle', parseFloat(e.target.value));
                this.engine.saveSession();
            });
        });
    }

    renderAngleSliders() {
        const container = document.getElementById('angleSliders');
        container.innerHTML = '';

        this.engine.joints.forEach((joint, index) => {
            const div = document.createElement('div');
            div.className = 'slider-group';
            div.innerHTML = `
                <label>Joint ${index + 1} Angle (${joint.axis.toUpperCase()})
                    <span class="slider-value">${joint.angle.toFixed(1)} deg</span>
                </label>
                <input type="range" id="angle${index}"
                       min="${joint.minAngle}" max="${joint.maxAngle}"
                       value="${joint.angle}" step="1">
            `;
            container.appendChild(div);

            document.getElementById(`angle${index}`).addEventListener('input', (e) => {
                const angle = parseFloat(e.target.value);
                this.engine.joints[index].angle = angle;

                const span = e.target.previousElementSibling.querySelector('.slider-value');
                span.textContent = angle.toFixed(1) + ' deg';

                this.calculateForward();
            });
        });
    }

    calculateForward() {
        const angles = this.engine.joints.map(joint => joint.angle);
        const result = this.engine.forwardKinematics(angles);
        this.displayResults(result);
        window.renderer.updateArm(angles);
        this.engine.saveSession();
    }

    calculateInverse() {
        const targetX = parseFloat(document.getElementById('targetX').value);
        const targetY = parseFloat(document.getElementById('targetY').value);
        const targetZ = parseFloat(document.getElementById('targetZ').value);

        const result = this.engine.inverseKinematics(targetX, targetY, targetZ);

        result.angles.forEach((angle, index) => {
            this.engine.joints[index].angle = angle;
            const slider = document.getElementById(`angle${index}`);
            if (slider) {
                slider.value = angle;
                slider.previousElementSibling.querySelector('.slider-value').textContent = angle.toFixed(1) + ' deg';
            }
        });

        this.displayResults(result);
        window.renderer.updateArm(result.angles);
        this.engine.saveSession();
    }

    displayResults(result) {
        const container = document.getElementById('resultsContainer');
        const stepsContainer = document.getElementById('stepsContainer');

        let html = '<div class="result-item">';
        html += '<div class="result-label">End-Effector Position:</div>';
        html += `<div class="result-value">X: ${result.position.x.toFixed(2)}mm | Y: ${result.position.y.toFixed(2)}mm | Z: ${result.position.z.toFixed(2)}mm</div>`;
        html += '</div>';

        html += '<div class="result-item">';
        html += '<div class="result-label">Joint Angles:</div>';
        html += '<div class="result-value">';
        result.angles.forEach((angle, i) => {
            html += `J${i + 1}: ${angle.toFixed(2)}deg `;
        });
        html += '</div></div>';

        const reach = Math.sqrt(result.position.x ** 2 + result.position.y ** 2 + result.position.z ** 2);
        html += '<div class="result-item">';
        html += '<div class="result-label">Total Reach:</div>';
        html += `<div class="result-value">${reach.toFixed(2)}mm</div>`;
        html += '</div>';

        container.innerHTML = html;

        let stepsHtml = '';
        this.engine.getCalculationSteps().forEach(step => {
            stepsHtml += `<div class="step-item">`;
            stepsHtml += `<div class="step-title">${step.title}</div>`;
            stepsHtml += `<div>${step.description}</div>`;
            stepsHtml += `<div class="step-formula">${step.formula}</div>`;
            stepsHtml += `</div>`;
        });
        stepsContainer.innerHTML = stepsHtml || '<p class="placeholder">Calculation steps will appear here...</p>';
    }

    saveSession() {
        this.engine.saveSession();
        alert('Session saved to browser cache');
    }

    loadSession() {
        this.engine.loadSession();
        this.renderUI();
        window.renderer.updateArm(this.engine.joints.map(joint => joint.angle));
        alert('Last session loaded');
    }

    clearSession() {
        if (confirm('Are you sure? This will clear all cached data.')) {
            this.engine.clearSession();
            this.renderUI();
            window.renderer.updateArm(this.engine.joints.map(joint => joint.angle));
            alert('Cache cleared');
        }
    }
}

// Initialize when DOM is ready
document.addEventListener('DOMContentLoaded', () => {
    window.uiController = new UIController();
});
