import { lazy, StrictMode, Suspense } from 'react';
import { createRoot } from 'react-dom/client';

import './vehicle_modeling_interface_styles.css';
import './ui/modeling_chat.css';
import { VehicleModelingInterface } from './VehicleModelingInterface.tsx';
import { Tooltips } from './ui/Tooltip.tsx';

const container = document.getElementById('root');
if (container === null) {
  throw new Error('index.html has no #root element');
}
const pageOnly = new URLSearchParams(location.search).get('agent') === 'ui';
const PageChat = lazy(() => import('./ui/PageChat.tsx'));
createRoot(container).render(
  <StrictMode>
    <Tooltips><VehicleModelingInterface pageOnly={pageOnly} /></Tooltips>
    {pageOnly && <Suspense><PageChat /></Suspense>}
  </StrictMode>,
);
