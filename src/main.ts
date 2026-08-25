import { RobotControllerApp } from './app/RobotControllerApp';

const root = document.querySelector<HTMLElement>('#app');
if (!root) throw new Error('App root not found');

const app = new RobotControllerApp(root);
window.addEventListener('pagehide', () => app.dispose(), { once: true });
