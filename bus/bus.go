// Package bus carries messages between the coordinator and the robots.
package bus

import (
	"errors"
	"fmt"
	"sync"
	"time"

	"github.com/nats-io/nats-server/v2/server"
	"github.com/nats-io/nats.go"
)

// Bus is the small part of publish/subscribe the fleet needs. Subjects are
// exact; wildcards are not supported.
type Bus interface {
	Publish(subject string, data []byte) error
	// Subscribe is active once it returns. Handlers for one subscription run
	// one at a time, in publish order. The returned func unsubscribes.
	Subscribe(subject string, h func([]byte)) (func() error, error)
	Close()
}

// Local delivers synchronously on the publisher's goroutine.
type Local struct {
	mu   sync.RWMutex
	subs map[string]map[int]func([]byte)
	next int
}

// NewLocal returns an in-process bus.
func NewLocal() *Local { return &Local{subs: map[string]map[int]func([]byte){}} }

func (l *Local) Publish(subject string, data []byte) error {
	l.mu.RLock()
	hs := make([]func([]byte), 0, 1)
	for _, h := range l.subs[subject] {
		hs = append(hs, h)
	}
	l.mu.RUnlock()
	for _, h := range hs {
		h(data)
	}
	return nil
}

func (l *Local) Subscribe(subject string, h func([]byte)) (func() error, error) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.subs[subject] == nil {
		l.subs[subject] = map[int]func([]byte){}
	}
	id := l.next
	l.next++
	l.subs[subject][id] = h
	return func() error {
		l.mu.Lock()
		defer l.mu.Unlock()
		delete(l.subs[subject], id)
		return nil
	}, nil
}

func (l *Local) Close() {}

// NATS is a bus over a NATS connection.
type NATS struct {
	conn *nats.Conn
	srv  *server.Server
}

// Dial connects to a running NATS server.
func Dial(url string) (*NATS, error) {
	c, err := nats.Connect(url, nats.Name("yardmaster"))
	if err != nil {
		return nil, fmt.Errorf("bus: connect %s: %w", url, err)
	}
	return &NATS{conn: c}, nil
}

// Embedded starts a NATS server inside this process, on a free loopback TCP
// port, and connects to it.
func Embedded() (*NATS, error) {
	s, err := server.NewServer(&server.Options{Host: "127.0.0.1", Port: server.RANDOM_PORT, NoLog: true, NoSigs: true})
	if err != nil {
		return nil, fmt.Errorf("bus: embedded server: %w", err)
	}
	go s.Start()
	if !s.ReadyForConnections(5 * time.Second) {
		s.Shutdown()
		return nil, errors.New("bus: embedded server not ready")
	}
	n, err := Dial(s.ClientURL())
	if err != nil {
		s.Shutdown()
		return nil, err
	}
	n.srv = s
	return n, nil
}

func (n *NATS) Publish(subject string, data []byte) error { return n.conn.Publish(subject, data) }

func (n *NATS) Subscribe(subject string, h func([]byte)) (func() error, error) {
	sub, err := n.conn.Subscribe(subject, func(m *nats.Msg) { h(m.Data) })
	if err != nil {
		return nil, err
	}
	return sub.Unsubscribe, n.conn.Flush()
}

// Close disconnects and stops the embedded server, if there is one.
func (n *NATS) Close() {
	n.conn.Close()
	if n.srv != nil {
		n.srv.Shutdown()
		n.srv.WaitForShutdown()
	}
}
