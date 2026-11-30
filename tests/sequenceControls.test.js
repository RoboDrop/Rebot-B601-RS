import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'vite';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';

test('legacy XY steps survive recovery but block Studio planning until removed', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:SequencePanel} = await server.ssrLoadModule('/web/src/panels/SequencePanel.jsx');
    const {defaultDocument, validateDocument} = await server.ssrLoadModule('/web/src/document.js');
    const saved = {...defaultDocument(), steps:[{kind:'linear_xy',name:'Old move',delta_xy:[.02,.01]}]};
    const doc = validateDocument(saved);
    assert.deepEqual(doc.steps[0].delta_xy, saved.steps[0].delta_xy);
    const props = {doc, q:doc.q, online:true, ready:true, hardware:{phase:'disconnected'}};
    const html = renderToStaticMarkup(React.createElement(SequencePanel, props));
    assert.match(html, /Remove legacy Linear XY steps to plan/);
    assert.match(html, /<button[^>]*disabled=""[^>]*>◇ Plan sequence/);
    assert.match(html, /aria-label="Remove step 1"/);
    assert.doesNotMatch(html, /＋ Linear XY|out-and-back|delta X|delta Y/);
    const withoutXY = {...doc,steps:[{kind:'wait',id:'wait',name:'Wait',seconds:1}]};
    const cleared = renderToStaticMarkup(React.createElement(SequencePanel, {...props,doc:withoutXY}));
    assert.match(cleared, /<button class="primary full">◇ Plan sequence/);
  } finally { await server.close(); }
});
