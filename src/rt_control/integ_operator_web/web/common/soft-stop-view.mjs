// What the soft-stop control shows for one /api/soft_stop reply; null means no answer.
export function softStopView(reply) {
  if (!reply?.available) {
    return {latched: false, canStop: true, canRelease: false, tone: 'warn', text: '软急停状态未知'};
  }
  const waiting = reply.waiting?.length ? '：' + reply.waiting.join('；') : '';
  switch (reply.state) {
    case 'normal':
      return {latched: false, canStop: true, canRelease: false, tone: '', text: ''};
    case 'stopping':
      return {latched: true, canStop: true, canRelease: false, tone: 'warn', text: '软急停：停车中' + waiting};
    case 'held':
      return {latched: true, canStop: true, canRelease: true, tone: 'warn', text: '软急停：已停稳，保持使能'};
    case 'unconfirmed':
      return {latched: true, canStop: true, canRelease: false, tone: 'bad', text: '软急停：未能确认停稳' + waiting};
    default:
      return {latched: true, canStop: true, canRelease: false, tone: 'warn', text: '软急停状态未知'};
  }
}
