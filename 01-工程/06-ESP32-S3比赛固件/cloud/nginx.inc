    location = /trail-car {
        return 302 /trail-car/;
    }
    location = /trail-car/device {
        client_max_body_size 20k;
        proxy_http_version 1.1;
        proxy_set_header Connection "";
        proxy_pass http://127.0.0.1:18765/device;
        proxy_read_timeout 5s;
    }
    location ^~ /trail-car/ {
        auth_basic "Trail car";
        auth_basic_user_file /etc/trail-car-diag/users.htpasswd;
        client_max_body_size 4k;
        proxy_http_version 1.1;
        proxy_set_header Connection "";
        proxy_set_header Authorization "";
        proxy_pass http://127.0.0.1:18765/;
        proxy_read_timeout 5s;
    }
