using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Mocks
{
    // ESP UART transcript. Deliver at most eight bytes per simulated IRQ interval.
    public class VoiceFeeder : IDoubleWordPeripheral, IKnownSize
    {
        public VoiceFeeder(IMachine machine, IUART uart)
        {
            this.machine = machine;
            this.uart = uart;
        }
        public void Send(string path)
        {
            var data = File.ReadAllBytes(path);
            int pos = 0;
            System.Action<TimeInterval> send = null;
            send = _ => {
                int end = System.Math.Min(pos + 8, data.Length);
                while(pos < end) uart.WriteChar(data[pos++]);
                if(pos < data.Length) machine.ScheduleAction(TimeInterval.FromMicroseconds(700), send);
            };
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1), send);
        }
        public long Size => 4;
        public uint ReadDoubleWord(long offset) => 0;
        public void WriteDoubleWord(long offset, uint value) {}
        public void Reset() {}
        private readonly IMachine machine;
        private readonly IUART uart;
    }
}
