package bus

import (
	"testing"
	"time"
)

func TestDeliveryOrderAndUnsubscribe(t *testing.T) {
	n, err := Embedded()
	if err != nil {
		t.Fatal(err)
	}
	for name, b := range map[string]Bus{"local": NewLocal(), "nats": n} {
		t.Run(name, func(t *testing.T) {
			defer b.Close()
			got := make(chan byte, 20)
			stop, err := b.Subscribe("a.b", func(d []byte) { got <- d[0] })
			if err != nil {
				t.Fatal(err)
			}
			for i := byte(0); i < 10; i++ {
				if err := b.Publish("a.b", []byte{i}); err != nil {
					t.Fatal(err)
				}
			}
			for i := byte(0); i < 10; i++ {
				select {
				case v := <-got:
					if v != i {
						t.Fatalf("message %d arrived as %d", v, i)
					}
				case <-time.After(5 * time.Second):
					t.Fatal("message lost")
				}
			}
			if err := stop(); err != nil {
				t.Fatal(err)
			}
		})
	}
}
