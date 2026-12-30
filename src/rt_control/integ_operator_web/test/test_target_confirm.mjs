import assert from 'node:assert/strict';
import {test} from 'node:test';
import {unchanged} from '../web/arm/target-confirm.mjs';

test('a different gear, target or axis list requires another preview', () => {
  const request = {gear: 'slow', target: {a: .1, b: .2}};
  assert(unchanged(request, {gear: 'slow', target: {b: .2, a: .1}}));
  for (const diff of [{gear: 'fast'}, {target: {a: .1, b: .3}}, {target: {a: .1}}, {target: {a: .1, c: .2}}]) {
    assert(!unchanged(request, {...request, ...diff}));
  }
});
