import { Fragment } from 'react';

import type { RotationReading } from '../service/vehicle_modeling_service_protocol.ts';

export function RotationRecordAsHeld({ reading, editable = false }: { reading: RotationReading; editable?: boolean }) {
  return (
    <div className="rotation-record">
      {reading.rollPitchYawRadians === null && (
        <p className="rotation-record-note">
          {editable ? (
            <>Invalid orientation. Enter three angles to replace it. <span className="zh">朝向无效，输入三个角度可替换。</span></>
          ) : (
            <>Invalid orientation. <span className="zh">朝向无效。</span></>
          )}
        </p>
      )}
      {reading.matrixRows !== null && (
        <>
          <span className="rotation-record-caption">
            Stored matrix <span className="zh">记录中的矩阵</span>
          </span>
          <span className="value matrix-rows">
            {reading.matrixRows.map((row, rowIndex) => (
              <span className="matrix-row" key={rowIndex}>
                {row.map((entry, column) => (
                  <Fragment key={column}>
                    {column > 0 && ' '}
                    <span className="matrix-entry">
                      {column === 0 && '['}
                      {String(entry)}
                      {column < 2 ? ',' : ']'}
                    </span>
                  </Fragment>
                ))}
              </span>
            ))}
          </span>
        </>
      )}
    </div>
  );
}
