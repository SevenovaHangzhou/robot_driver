import assert from 'node:assert/strict';
import {test} from 'node:test';
import {softStopView} from '../web/common/soft-stop-view.mjs';

const reply = (state, waiting = []) => ({available: true, state, waiting});

test('release is offered only after the stop is confirmed', () => {
  for (const state of ['normal', 'stopping', 'unconfirmed', 'something-new']) {
    assert.equal(softStopView(reply(state)).canRelease, false, state);
  }
  assert.equal(softStopView(reply('held')).canRelease, true);
});
test('stopping stays available in every state, also without an answer', () => {
  for (const value of [null, {available: false}, reply('normal'), reply('held')]) {
    assert.equal(softStopView(value).canStop, true);
  }
});
test('a lost connection never shows as normal, and the missing evidence is named', () => {
  assert.match(softStopView(null).text, /未知/);
  assert.match(softStopView(reply('unconfirmed', ['base: braking'])).text, /base: braking/);
});
