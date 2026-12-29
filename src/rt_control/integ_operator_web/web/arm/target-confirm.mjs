// A joint-target review is valid only for the values shown in the dialog.
export function unchanged(request, state) {
  return request.gear === state.gear && Object.keys(request.target).length === Object.keys(state.target).length &&
    Object.entries(request.target).every(([name, value]) => state.target[name] === value);
}
