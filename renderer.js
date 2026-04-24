// 3D Renderer using Canvas
class Renderer3D {
    constructor() {
        this.canvas = document.getElementById('canvas3D');
        this.ctx = this.canvas.getContext('2d');
        this.width = this.canvas.width = this.canvas.offsetWidth;
        this.height = this.canvas.height = this.canvas.offsetHeight;

        this.rotationX = 0.5;
        this.rotationY = 0.5;
        this.zoom = 1.5;

        this.isDragging = false;
        this.lastX = 0;
        this.lastY = 0;

        this.armSegments = [];
        this.targetPosition = { x: 0, y: 0, z: 0 };

        this.setupMouseControls();
        this.setupResizeHandler();
        this.animate();
    }

    setupMouseControls() {
        this.canvas.addEventListener('mousedown', (e) => {
            this.isDragging = true;
            this.lastX = e.clientX;
            this.lastY = e.clientY;
        });

        this.canvas.addEventListener('mousemove', (e) => {
            if (!this.isDragging) {
                return;
            }

            const deltaX = e.clientX - this.lastX;
            const deltaY = e.clientY - this.lastY;

            this.rotationY += deltaX * 0.01;
            this.rotationX += deltaY * 0.01;

            this.lastX = e.clientX;
            this.lastY = e.clientY;
        });

        this.canvas.addEventListener('mouseup', () => {
            this.isDragging = false;
        });

        this.canvas.addEventListener('mouseleave', () => {
            this.isDragging = false;
        });

        this.canvas.addEventListener('wheel', (e) => {
            e.preventDefault();
            this.zoom *= (1 - e.deltaY * 0.001);
            this.zoom = Math.max(0.5, Math.min(3, this.zoom));
        });

        this.canvas.addEventListener('dblclick', () => {
            this.rotationX = 0.5;
            this.rotationY = 0.5;
            this.zoom = 1.5;
        });
    }

    setupResizeHandler() {
        window.addEventListener('resize', () => {
            this.width = this.canvas.width = this.canvas.offsetWidth;
            this.height = this.canvas.height = this.canvas.offsetHeight;
        });
    }

    updateArm(angles) {
        this.armSegments = [];

        const controller = window.uiController;
        if (!controller || !controller.engine) {
            return;
        }

        const chainState = controller.engine.computeChainState(angles);

        this.armSegments.push({ x: 0, y: 0, z: 0, type: 'joint', radius: 8 });

        chainState.segments.forEach((segment) => {
            this.armSegments.push({
                start: { ...segment.start },
                end: { ...segment.end },
                type: 'link',
                length: segment.length,
                angle: segment.angle,
                axis: segment.axis,
                index: segment.index
            });

            this.armSegments.push({
                ...segment.end,
                type: 'joint',
                radius: 6,
                angle: segment.angle
            });
        });

        this.targetPosition = chainState.endEffector;
    }

    project3D(point) {
        let x = point.x;
        let y = point.y;
        let z = point.z;

        const cosX = Math.cos(this.rotationX);
        const sinX = Math.sin(this.rotationX);
        const y2 = y * cosX - z * sinX;
        const z2 = y * sinX + z * cosX;

        const cosY = Math.cos(this.rotationY);
        const sinY = Math.sin(this.rotationY);
        const x2 = x * cosY + z2 * sinY;
        const z3 = -x * sinY + z2 * cosY;

        const scale = 1 / (1 + z3 / 500);
        const screenX = this.width / 2 + x2 * scale * this.zoom * 2;
        const screenY = this.height / 2 - y2 * scale * this.zoom * 2;

        return { screenX, screenY, depth: z3 };
    }

    animate() {
        this.ctx.fillStyle = '#1a1a1a';
        this.ctx.fillRect(0, 0, this.width, this.height);

        this.drawGrid();
        this.drawArm();

        if (this.targetPosition) {
            this.drawTargetPosition();
        }

        this.drawAxes();
        requestAnimationFrame(() => this.animate());
    }

    drawGrid() {
        const gridSize = 100;
        const gridCount = 5;

        this.ctx.strokeStyle = '#333';
        this.ctx.lineWidth = 1;

        for (let i = -gridCount; i <= gridCount; i++) {
            const p1 = this.project3D({ x: i * gridSize, y: -gridCount * gridSize, z: 0 });
            const p2 = this.project3D({ x: i * gridSize, y: gridCount * gridSize, z: 0 });
            this.ctx.beginPath();
            this.ctx.moveTo(p1.screenX, p1.screenY);
            this.ctx.lineTo(p2.screenX, p2.screenY);
            this.ctx.stroke();

            const p3 = this.project3D({ x: -gridCount * gridSize, y: i * gridSize, z: 0 });
            const p4 = this.project3D({ x: gridCount * gridSize, y: i * gridSize, z: 0 });
            this.ctx.beginPath();
            this.ctx.moveTo(p3.screenX, p3.screenY);
            this.ctx.lineTo(p4.screenX, p4.screenY);
            this.ctx.stroke();
        }
    }

    drawArm() {
        const sortedSegments = [...this.armSegments].sort((a, b) => {
            const depthA = (a.start?.z || a.z || 0);
            const depthB = (b.start?.z || b.z || 0);
            return depthA - depthB;
        });

        sortedSegments.forEach((segment) => {
            if (segment.type === 'link') {
                this.drawLink(segment);
            } else if (segment.type === 'joint') {
                this.drawJoint(segment);
            }
        });
    }

    drawLink(link) {
        const start = this.project3D(link.start);
        const end = this.project3D(link.end);

        this.ctx.strokeStyle = '#2196F3';
        this.ctx.lineWidth = 8;
        this.ctx.lineCap = 'round';
        this.ctx.beginPath();
        this.ctx.moveTo(start.screenX, start.screenY);
        this.ctx.lineTo(end.screenX, end.screenY);
        this.ctx.stroke();

        const midX = (start.screenX + end.screenX) / 2;
        const midY = (start.screenY + end.screenY) / 2;

        this.ctx.fillStyle = '#FF9800';
        this.ctx.font = '12px Arial';
        this.ctx.textAlign = 'center';
        this.ctx.fillText(
            `J${link.index + 1} ${link.axis.toUpperCase()}: ${link.angle.toFixed(0)}deg`,
            midX,
            midY - 10
        );
    }

    drawJoint(joint) {
        const proj = this.project3D(joint);

        this.ctx.fillStyle = '#4CAF50';
        this.ctx.beginPath();
        this.ctx.arc(proj.screenX, proj.screenY, joint.radius * this.zoom, 0, Math.PI * 2);
        this.ctx.fill();

        this.ctx.strokeStyle = '#90EE90';
        this.ctx.lineWidth = 2;
        this.ctx.stroke();
    }

    drawTargetPosition() {
        const proj = this.project3D(this.targetPosition);

        this.ctx.fillStyle = 'rgba(255, 67, 54, 0.3)';
        this.ctx.beginPath();
        this.ctx.arc(proj.screenX, proj.screenY, 15 * this.zoom, 0, Math.PI * 2);
        this.ctx.fill();

        this.ctx.strokeStyle = '#f44336';
        this.ctx.lineWidth = 2;
        this.ctx.stroke();

        this.ctx.fillStyle = '#f44336';
        this.ctx.font = 'bold 14px Arial';
        this.ctx.textAlign = 'center';
        this.ctx.fillText('EE', proj.screenX, proj.screenY + 25);

        this.ctx.fillStyle = '#FFF';
        this.ctx.font = '11px Arial';
        this.ctx.fillText(
            `(${this.targetPosition.x.toFixed(0)}, ${this.targetPosition.y.toFixed(0)}, ${this.targetPosition.z.toFixed(0)})`,
            proj.screenX,
            proj.screenY - 20
        );
    }

    drawAxes() {
        const origin = this.project3D({ x: 0, y: 0, z: 0 });
        const axisLength = 100;

        const xEnd = this.project3D({ x: axisLength, y: 0, z: 0 });
        this.ctx.strokeStyle = '#f44336';
        this.ctx.lineWidth = 2;
        this.ctx.beginPath();
        this.ctx.moveTo(origin.screenX, origin.screenY);
        this.ctx.lineTo(xEnd.screenX, xEnd.screenY);
        this.ctx.stroke();
        this.ctx.fillStyle = '#f44336';
        this.ctx.font = 'bold 12px Arial';
        this.ctx.fillText('X', xEnd.screenX + 5, xEnd.screenY);

        const yEnd = this.project3D({ x: 0, y: axisLength, z: 0 });
        this.ctx.strokeStyle = '#4CAF50';
        this.ctx.lineWidth = 2;
        this.ctx.beginPath();
        this.ctx.moveTo(origin.screenX, origin.screenY);
        this.ctx.lineTo(yEnd.screenX, yEnd.screenY);
        this.ctx.stroke();
        this.ctx.fillStyle = '#4CAF50';
        this.ctx.fillText('Y', yEnd.screenX + 5, yEnd.screenY);

        const zEnd = this.project3D({ x: 0, y: 0, z: axisLength });
        this.ctx.strokeStyle = '#2196F3';
        this.ctx.lineWidth = 2;
        this.ctx.beginPath();
        this.ctx.moveTo(origin.screenX, origin.screenY);
        this.ctx.lineTo(zEnd.screenX, zEnd.screenY);
        this.ctx.stroke();
        this.ctx.fillStyle = '#2196F3';
        this.ctx.fillText('Z', zEnd.screenX + 5, zEnd.screenY);
    }
}

// Initialize renderer when DOM is ready
document.addEventListener('DOMContentLoaded', () => {
    window.renderer = new Renderer3D();

    if (window.uiController && window.uiController.engine) {
        const angles = window.uiController.engine.joints.map(joint => joint.angle);
        window.renderer.updateArm(angles);
    }
});
